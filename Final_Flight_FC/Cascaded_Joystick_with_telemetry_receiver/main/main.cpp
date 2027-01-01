#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include <cmath>
#define EIGEN_NO_MALLOC 
#include "Eigen/Eigen/Core"
#include "Eigen/Eigen/Dense"
#include "esp_timer.h"
#include "driver/rmt_common.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_types.h"
#include "driver/spi_master.h"


static const char *TAG = "Kalman";
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

#define DYNAMIC_Q 0

struct __attribute__((packed)) Control
{
    int16_t throttle;
    int16_t pitch_setpoint;
    int16_t roll_setpoint;
};

struct __attribute__((packed)) Acknowledge
{
    float p = 0;
    float r = 0;
    float pitch_setpoint = 0;
    float roll_setpoint = 0;

    uint32_t t_ms = 0;
};

class SPI_MANAGER
{
    public:
    void initialise(spi_device_handle_t &device)
    {
        spi_bus_config_t bus_config = {};
        bus_config.miso_io_num = GPIO_NUM_19;
        bus_config.mosi_io_num = GPIO_NUM_23;
        bus_config.sclk_io_num = GPIO_NUM_18;
        bus_config.quadwp_io_num = -1;
        bus_config.quadhd_io_num = -1;
        bus_config.max_transfer_sz = 4092;

        spi_device_interface_config_t device_config = {};
        device_config.clock_speed_hz = 8000000;
        device_config.mode = 0;
        device_config.spics_io_num = GPIO_NUM_5;
        device_config.queue_size = 7;
        device_config.address_bits = 8;

        spi_bus_initialize(SPI3_HOST, &bus_config, SPI_DMA_CH_AUTO);
        spi_bus_add_device(SPI3_HOST, &device_config, &device);

        gpio_set_direction(GPIO_NUM_4, GPIO_MODE_OUTPUT);
    }
};

class Radio
{
    private:
    spi_device_handle_t radio;

    public:
    void set_device_handle(spi_device_handle_t radio)
    {
        this->radio = radio;
    }

    void config(uint8_t cmd, uint8_t address, uint8_t data) // writes settings to registers, cmd is asking if you want to read or write, address is asking where you want to write, data is what you want to write. SPI transmits 2 bytes. cmd | addr and data.
    {
        spi_transaction_t t = {};
        t.addr = cmd | address; // this combines the 001A AAAA thing
        t.tx_buffer = &data;
        t.length = 8;
        spi_device_polling_transmit(radio, &t);
    }

    void initialise_tx()
    {
        config(0x20, 0x06, 0x07);
        config(0x20, 0x01, 0x00); // Auto Ack disabled on all pipes 
        config(0x20, 0x04, 0x00); // auto retransmitoff 
        config(0x20, 0x07, 0x70); // Clear all flags this is the status register
        config(0x20, 0x00, 0x7E); // PWR_UP + TX mode + 2-byte CRC
        esp_rom_delay_us(2000);   // settling time
    }

    void switch_to_tx()
    {
        gpio_set_level(GPIO_NUM_4, 0);
        config(0x20, 0x00, 0x7E); // ptx 2 byte crc
        config(0x20, 0x07, 0x70); // Clear all flags this is the status register
    }

    void initialise_rx()
    {
        config(0x20, 0x06, 0x07);
        config(0x20, 0x01, 0x00); // Auto Ack disabled on all pipes 
        config(0x20, 0x07, 0x70); // clear flags this is the status register
        config(0x20, 0x00, 0x7F); // PWR_UP + RX mode + 2-byte CRC
        config(0x20, 0x04, 0x00); // auto-retransmit off
        esp_rom_delay_us(2000);

        config(0x20, 0x11, 0x06); // 6 byte struct receive, since this is the control packet

        taskENTER_CRITICAL(&mux);
        gpio_set_level(GPIO_NUM_4, 1);
        taskEXIT_CRITICAL(&mux);
        esp_rom_delay_us(130);
    }

    void switch_to_rx()
    {
        gpio_set_level(GPIO_NUM_4, 0);
        config(0xE2, 0x00, 0x00); // flush rx
        config(0x20, 0x00, 0x7F); // PWR_UP + RX mode + 2-byte CRC
        config(0x20, 0x07, 0x70); // clear flags this is the status register
        config(0x20, 0x11, 0x06); // 6 byte struct receive, since this is the control packet

        gpio_set_level(GPIO_NUM_4, 1);
        esp_rom_delay_us(130); // enters rx in 130 us

    }

    bool data_ready_rx()
    {
        uint8_t status = 0;
        spi_transaction_t t = {};
        t.addr = 0x00 | 0x07;
        t.length = 8;
        t.rx_buffer = &status;

        spi_device_polling_transmit(radio, &t);

        return ((status & 0x40) != 0);
    }

    void transmit(uint8_t address, void *packet, int16_t bits) // broadcasts int32 data
    {
        config(0x20, 0x07, 0x30); // clear TX_DS and MAX_RT before sending
        config(0xE1, 0x00, 0x00);

        spi_transaction_t t = {};
        t.addr = address;
        t.tx_buffer = packet;
        t.length = bits;

        spi_device_polling_transmit(radio, &t);

        taskENTER_CRITICAL(&mux);
        gpio_set_level(GPIO_NUM_4, 1);
        esp_rom_delay_us(11);
        gpio_set_level(GPIO_NUM_4, 0);
        taskEXIT_CRITICAL(&mux);
    }

    void receive(void *packet, int16_t bits)
    {
        spi_transaction_t t = {};
        t.addr = 0x61;
        t.length = bits;
        t.rx_buffer = packet;

        spi_device_polling_transmit(radio, &t);

        config(0x20, 0x07, 0x40); // clear RX_DR
    }

    spi_device_handle_t* get_device_handle()
    {
        return &radio;
    }
};

class PIDControl
{
    private: 
    float kp;
    float ki;
    float kd;

    float error = 0;
    float prev_error = 0;
    float sum_error = 0;
    float dt = 0;

    float max_clamp = 0;
    float min_clamp = 0;
    float integral_clamp = 0;

    public:
    void init_pid(float kp, float ki, float kd)
    {
        this->kp = kp;
        this->ki = ki;
        this->kd = kd;
    }

    void reset()
    {
        error = 0;
        prev_error = 0;
        sum_error = 0;
    }

    float compute_clean_derivative(float past_val, float curr_val, float dt, float past_clean_d, float cutoff_hz = 30)
    {
        if(dt <= 0)
        {
            dt = 0.002f;
        }
        float tau = 1/(2.0f*(float)M_PI*cutoff_hz);
        float alpha = dt/(tau + dt);
        float dirty_d = (curr_val - past_val)/dt;
        float clean_d = past_clean_d + alpha*(dirty_d-past_clean_d);

        return clean_d;
    }

    float compute_signal(float measurement, float setpoint, float dt, float current_rate, bool allow_i = true)
    {
        error = setpoint - measurement;

        if(allow_i)
        {
            sum_error = sum_error + error*dt;

            if(sum_error > integral_clamp)
            {
                sum_error = integral_clamp;
            }

            if(sum_error < -1*integral_clamp)
            {
                sum_error = -1*integral_clamp;
            }
        }
        else
        {
            sum_error = 0;
        }

        float signal = kp*error + ki*sum_error - kd*current_rate;

        prev_error = error;

        if(signal > max_clamp)
        {
            return max_clamp;
        }

        else if(signal < min_clamp)
        {
            return min_clamp;
        }

        else
        {
            return signal;
        }
    }

    void set_maxclamp(float maxclamp)
    {
        max_clamp = maxclamp;
    }

    void set_minclamp(float minclamp)
    {
        min_clamp = minclamp;
    }

    void set_integral_clamp(float integralclamp)
    {
        integral_clamp = integralclamp;
    }
};

class DShot
{
    private:
        rmt_channel_handle_t tx_channel = NULL;
        rmt_tx_channel_config_t tx_channel_config = {};
        rmt_transmit_config_t transmit_config = {};

        rmt_symbol_word_t bit_0;
        rmt_symbol_word_t bit_1;

        rmt_encoder_handle_t encoder_handle;
        rmt_bytes_encoder_config_t encoder_config = {};
        
        uint16_t dshot_packet = 0; 
        
    public:
        void init_tx(gpio_num_t gpio_pin)
        {
            tx_channel_config.gpio_num = gpio_pin;
            tx_channel_config.clk_src = RMT_CLK_SRC_DEFAULT;
            tx_channel_config.resolution_hz = 40000000; 
            tx_channel_config.mem_block_symbols = 64;
            tx_channel_config.trans_queue_depth = 1;
            tx_channel_config.flags.invert_out = false;
            
            rmt_new_tx_channel(&tx_channel_config, &tx_channel);
            rmt_enable(tx_channel);

            transmit_config.loop_count = 0;
        }

        void init_encoder()
        {
            bit_0.duration0 = 50;
            bit_0.level0 = 1;
            bit_0.duration1 = 84;
            bit_0.level1 = 0;

            bit_1.duration0 = 100;
            bit_1.level0 = 1;
            bit_1.duration1 = 34;
            bit_1.level1 = 0;
            
            encoder_config.bit0 = bit_0;
            encoder_config.bit1 = bit_1;
            encoder_config.flags.msb_first = true;
    
            rmt_new_bytes_encoder(&encoder_config, &encoder_handle);
        }

        void IRAM_ATTR send_throttle(uint16_t throttle) // separated the send and the wait
        {
            uint16_t packet = throttle << 1 | 0;
            uint16_t crc = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
            
            packet = (packet << 4) | crc;
            dshot_packet = __builtin_bswap16(packet);
            
            rmt_transmit(tx_channel, encoder_handle, &dshot_packet, 2, &transmit_config);
        }

        void IRAM_ATTR wait_done()
        {
            rmt_tx_wait_all_done(tx_channel, -1); 
        }
};

class I2C_manager
{
    private:
    i2c_master_bus_handle_t bus_handle;

    public:
    void i2c_bus_setup(gpio_num_t sda_pin, gpio_num_t scl_pin)
    {
        i2c_master_bus_config_t bus_config = {};
        bus_config.i2c_port = I2C_NUM_0;
        bus_config.sda_io_num = sda_pin;
        bus_config.scl_io_num = scl_pin;
        bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_config.glitch_ignore_cnt = 7;
        bus_config.flags.enable_internal_pullup = true;

        i2c_new_master_bus(&bus_config, &bus_handle);
    }

    i2c_master_bus_handle_t get_bus_handle()
    {
        return bus_handle;
    }
};

class attitude
{
    private:
    // MPU6050 Variables
    float gyro[3]; // radians per second
    float acc[3]; // raw, conversion is not required
    float ypr[3] = {0, 0, 0}; // radians
    float temperature;

    uint8_t raw_mpu_data[14] = {0}; // unstitched
    u_int8_t raw_mag_data[6] = {0}; // unstitched
    int16_t raw_acc_data[3] = {0}; // stitched 
    int16_t raw_gyro_data[3] = {0}; // stitched
    int16_t raw_magnetic_data[3] = {0}; // stitched


    int16_t x_offset_mag = 0;
    int16_t y_offset_mag = 0;
    int16_t z_offset_mag = 0;

    int16_t x_offset_gyro = 0;
    int16_t y_offset_gyro = 0;
    int16_t z_offset_gyro = 0;

    int16_t x_offset_acc = 0;
    int16_t y_offset_acc = 0;
    int16_t z_offset_acc = 0;


    i2c_master_dev_handle_t mpu_handle;
    i2c_master_dev_handle_t mag_handle;

    uint8_t raw_data_address_mpu[1] = {0x3B}; 
    uint8_t mag_x_address[1] = {0x03}; // 6 bytes from here, address for hmc5883L

    public:
    void initialise_mpu(i2c_master_bus_handle_t bus_handle)
    {
        i2c_device_config_t mpu_config = {};
        mpu_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        mpu_config.device_address = 0x68;
        mpu_config.scl_speed_hz = 400000;
        ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &mpu_config, &mpu_handle));

        uint8_t pwr_mgmt[2]    = {0x6B, 0x00}; // Wake up
        uint8_t MPU_config[2]  = {0x1A, 0x03}; // Gyro DLPF = 41 Hz 
        uint8_t gyro_config[2] = {0x1B, 0x08}; // 500 deg/s
        uint8_t acc_config[2]  = {0x1C, 0x10}; // 8g
        uint8_t acc_config2[2] = {0x1D, 0x04}; // Accel DLPF 20 Hz

        ESP_ERROR_CHECK(i2c_master_transmit(mpu_handle, pwr_mgmt, 2, 100));
        vTaskDelay(pdMS_TO_TICKS(50));
        ESP_ERROR_CHECK(i2c_master_transmit(mpu_handle, MPU_config, 2, 100));
        ESP_ERROR_CHECK(i2c_master_transmit(mpu_handle, gyro_config, 2, 100));
        ESP_ERROR_CHECK(i2c_master_transmit(mpu_handle, acc_config, 2, 100));
        ESP_ERROR_CHECK(i2c_master_transmit(mpu_handle, acc_config2, 2, 100));
    }


    void initialise_magnetometer(i2c_master_bus_handle_t bus_handle)
    {
        i2c_device_config_t device_config = {};
        device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        device_config.device_address = 0x1E; 
        device_config.scl_speed_hz = 400000; 
        i2c_master_bus_add_device(bus_handle, &device_config, &mag_handle);

        uint8_t cfg_a[2] = {0x00, 0x78}; // 75 hz sample rate
        uint8_t mode_register[2] = {0x02, 0x00}; // set to continuous measurement mode


        i2c_master_transmit(mag_handle, cfg_a, sizeof(cfg_a), -1);
        i2c_master_transmit(mag_handle, mode_register, sizeof(mode_register), -1);
    }

    void update_mpu(float yprm[], float w_b[])
    {
        i2c_master_transmit_receive(mpu_handle, raw_data_address_mpu, 1, raw_mpu_data, 14, 50);

        raw_acc_data[0] = static_cast<int16_t>((raw_mpu_data[0] << 8) | raw_mpu_data[1]);
        raw_acc_data[1] = static_cast<int16_t>((raw_mpu_data[2] << 8) | raw_mpu_data[3]);
        raw_acc_data[2] = static_cast<int16_t>((raw_mpu_data[4] << 8) | raw_mpu_data[5]);

        raw_gyro_data[0] = static_cast<int16_t>((raw_mpu_data[8] << 8) | raw_mpu_data[9]);
        raw_gyro_data[1] = static_cast<int16_t>((raw_mpu_data[10] << 8) | raw_mpu_data[11]);
        raw_gyro_data[2] = static_cast<int16_t>((raw_mpu_data[12] << 8) | raw_mpu_data[13]);

        raw_gyro_data[0] = raw_gyro_data[0] - x_offset_gyro;
        raw_gyro_data[1] = raw_gyro_data[1] - y_offset_gyro;
        raw_gyro_data[2] = raw_gyro_data[2] - z_offset_gyro;

        raw_acc_data[0] = raw_acc_data[0] - x_offset_acc;
        raw_acc_data[1] = raw_acc_data[1] - y_offset_acc;
        raw_acc_data[2] = raw_acc_data[2] - z_offset_acc;

        gyro[0] = (((float)raw_gyro_data[0]) / 65.5f)*M_PI/180.0; // b_w_x
        gyro[1] = (((float)raw_gyro_data[1]) / 65.5f)*M_PI/180.0; // b_w_y
        gyro[2] = (((float)raw_gyro_data[2]) / 65.5f)*M_PI/180.0; // b_w_z all in radians
        
        ypr[1] = atan2f(-raw_acc_data[0], sqrtf(raw_acc_data[1] * raw_acc_data[1] + raw_acc_data[2] * raw_acc_data[2])); // pitch 
        ypr[2] = atan2f(raw_acc_data[1], raw_acc_data[2]); // roll 

        yprm[0] = ypr[0];
        yprm[1] = ypr[1];
        yprm[2] = ypr[2];

        w_b[0] = gyro[0];
        w_b[1] = gyro[1];
        w_b[2] = gyro[2];
    }

    void update_magnetometer(float yprm[]) // in radians)
    {
        i2c_master_transmit_receive(mag_handle, mag_x_address, 1, raw_mag_data, 6, 50);
        
        raw_magnetic_data[0] = static_cast<int16_t>((raw_mag_data[0] << 8) | raw_mag_data[1]); // x
        raw_magnetic_data[1] = static_cast<int16_t>((raw_mag_data[4] << 8) | raw_mag_data[5]); // y
        raw_magnetic_data[2] = static_cast<int16_t>((raw_mag_data[2] << 8) | raw_mag_data[3]); // z

        raw_magnetic_data[0] = raw_magnetic_data[0] - x_offset_mag;
        raw_magnetic_data[1] = raw_magnetic_data[1] - y_offset_mag;
        raw_magnetic_data[2] = raw_magnetic_data[2] - z_offset_mag;

        Eigen::Matrix3f R;
        R << cosf(ypr[1]), sinf(ypr[1])*sinf(ypr[2]), cosf(ypr[2])*sinf(ypr[1]), 
             0,            cosf(ypr[2]),              -sinf(ypr[2]), 
             -sinf(ypr[1]), sinf(ypr[2])*cosf(ypr[1]), cosf(ypr[2])*cosf(ypr[1]);

        Eigen::Vector3f b_M_R;
        b_M_R << raw_magnetic_data[0], raw_magnetic_data[1], raw_magnetic_data[2];

        Eigen::Vector3f v1_M_r = R * b_M_R;

        ypr[0] = atan2f(static_cast<float>(-v1_M_r(1)), static_cast<float>(v1_M_r(0)));

        yprm[0] = ypr[0];
        yprm[1] = ypr[1];
        yprm[2] = ypr[2];
    }

    void calibrate(float yprm[], float w_b[], bool mag_cali, bool acc_cali)
    {
        if(acc_cali == 1)
        {
            vTaskDelay(pdMS_TO_TICKS(3000));
            x_offset_acc = 0;
            y_offset_acc = 0;
            z_offset_acc = 0;

            x_offset_gyro = 0;
            y_offset_gyro = 0;
            z_offset_gyro = 0;

            x_offset_mag = 0; 
            y_offset_mag = 0; 
            z_offset_mag = 0;

            int32_t x_min = 32000;
            int32_t y_min = 32000; 
            int32_t z_min = 32000;
            int32_t x_max = -32000;
            int32_t y_max = -32000;
            int32_t z_max = -32000;

            ESP_LOGI(TAG, "Calibrating Accelerometer and Gyroscope.");
            vTaskDelay(pdMS_TO_TICKS(3000));
            int32_t acc_sum[3] = {0, 0, 0};
            int32_t gyro_sum[3] = {0, 0, 0};

            for(int i = 0; i < 5000; i++)
            {
                update_mpu(yprm, w_b);
                
                acc_sum[0] = acc_sum[0] + raw_acc_data[0];
                acc_sum[1] = acc_sum[1] + raw_acc_data[1];
                acc_sum[2] = acc_sum[2] + raw_acc_data[2];

                gyro_sum[0] = gyro_sum[0] + raw_gyro_data[0];
                gyro_sum[1] = gyro_sum[1] + raw_gyro_data[1];
                gyro_sum[2] = gyro_sum[2] + raw_gyro_data[2];
                
                vTaskDelay(pdMS_TO_TICKS(2)); 
            }

            x_offset_acc = acc_sum[0] / 5000;
            y_offset_acc = acc_sum[1] / 5000;
            z_offset_acc = (acc_sum[2] / 5000) - 4096; // 4096 because range is 8g.

            x_offset_gyro = gyro_sum[0] / 5000;
            y_offset_gyro = gyro_sum[1] / 5000;
            z_offset_gyro = gyro_sum[2] / 5000;
        }
        
        else
        {
            x_offset_acc = 303;
            y_offset_acc = 57;
            z_offset_acc = 120;

            x_offset_gyro = 0;
            y_offset_gyro = 0;
            z_offset_gyro = 0;

            ESP_LOGI(TAG, "Calibrating Gyroscope.");
            vTaskDelay(pdMS_TO_TICKS(3000));
            int32_t gyro_sum[3] = {0, 0, 0};

            for(int i = 0; i < 5000; i++)
            {
                update_mpu(yprm, w_b);

                gyro_sum[0] = gyro_sum[0] + raw_gyro_data[0];
                gyro_sum[1] = gyro_sum[1] + raw_gyro_data[1];
                gyro_sum[2] = gyro_sum[2] + raw_gyro_data[2];
                
                vTaskDelay(pdMS_TO_TICKS(2)); 
            }

            x_offset_gyro = gyro_sum[0] / 5000;
            y_offset_gyro = gyro_sum[1] / 5000;
            z_offset_gyro = gyro_sum[2] / 5000;
        }

        x_offset_mag = 0; 
        y_offset_mag = 0; 
        z_offset_mag = 0;

        int32_t x_min = 32000; 
        int32_t y_min = 32000; 
        int32_t z_min = 32000;
        int32_t x_max = -32000; 
        int32_t y_max = -32000; 
        int32_t z_max = -32000;

        if(mag_cali == 1)
        {
            ESP_LOGI(TAG, "Spin Sensor about all 3 axes. Starting calibration in 3 seconds.");
            vTaskDelay(pdMS_TO_TICKS(3000));
            ESP_LOGI(TAG, "Started.");

            for(int i = 0; i < 1000; i++)
            {
                update_mpu(yprm, w_b);
                update_magnetometer(yprm); 
                
                if(raw_magnetic_data[0] < x_min) x_min = raw_magnetic_data[0];
                if(raw_magnetic_data[1] < y_min) y_min = raw_magnetic_data[1];
                if(raw_magnetic_data[2] < z_min) z_min = raw_magnetic_data[2];

                if(raw_magnetic_data[0] > x_max) x_max = raw_magnetic_data[0];
                if(raw_magnetic_data[1] > y_max) y_max = raw_magnetic_data[1];
                if(raw_magnetic_data[2] > z_max) z_max = raw_magnetic_data[2];  
                
                vTaskDelay(pdMS_TO_TICKS(15));
            }
            
            x_offset_mag = (x_min + x_max) / 2;
            y_offset_mag = (y_min + y_max) / 2;
            z_offset_mag = (z_min + z_max) / 2;
        }
        
    }
};



extern "C" void app_main(void)
{
    const char* attitude_estimation = "Attitude_Estimation";
    float deg_rad = M_PI/180.0;
    float rad_deg = 180.0/M_PI;

    I2C_manager manager;
    manager.i2c_bus_setup(GPIO_NUM_21, GPIO_NUM_22);
    
    SPI_MANAGER spi_manager;
    Radio radio;
    spi_device_handle_t radio_handle;
    spi_manager.initialise(radio_handle);
    radio.set_device_handle(radio_handle);
    
    
    attitude kalman;
    kalman.initialise_mpu(manager.get_bus_handle());
    // kalman.initialise_magnetometer(manager.get_bus_handle());

    float yprm[] = {0, 0, 0}; 
    float w_b[3];
    float dt = 0.002; // this is the target, dt is dynamically calculated evry loop

    kalman.calibrate(yprm, w_b, 0, 0);
    radio.initialise_rx();

    //step 0
    kalman.update_mpu(yprm, w_b);
    // kalman.update_magnetometer(attitude_arr); // 6 dof for now

    float c_phi2 = cos((yprm[2] * 0.5f));
    float s_phi2 = sin((yprm[2] * 0.5f));
    
    float c_theta2 = cos((yprm[1] * 0.5f));
    float s_theta2 = sin((yprm[1] * 0.5f));
    
    float c_psi2 = cos((yprm[0] * 0.5f));
    float s_psi2 = sin((yprm[0] * 0.5f));

    Eigen::Vector4f m_k;
    Eigen::Matrix4f S_k;

    Eigen::Matrix4f I;
    Eigen::Matrix4f B;
    Eigen::Matrix4f F;
    Eigen::Vector4f m_kp;
    Eigen::Matrix4f S_kp;

    Eigen::Matrix4f Q; 
    Eigen::Matrix4f R; 
    Eigen::Matrix4f K_k;

    Eigen::Vector4f z_k;
    float yaw_pred;
    Eigen::Vector3f ypr_estimate;
    

    m_k << c_phi2 * c_theta2 * c_psi2 + s_phi2 * s_theta2 * s_psi2, 
            s_phi2 * c_theta2 * c_psi2 - c_phi2 * s_theta2 * s_psi2, 
            c_phi2 * s_theta2 * c_psi2 + s_phi2 * c_theta2 * s_psi2, 
            c_phi2 * c_theta2 * s_psi2 - s_phi2 * s_theta2 * c_psi2;
    
    S_k << 5, 0, 0, 0, 
            0, 5, 0, 0, 
            0, 0, 5, 0, 
            0, 0, 0, 5;

    I.setIdentity();

    B << 0, -w_b[0], -w_b[1], -w_b[2], 
        w_b[0], 0, w_b[2], -w_b[1], 
        w_b[1], -w_b[2], 0, w_b[0], 
        w_b[2], w_b[1], -w_b[0], 0;
    
    F = I + (0.5f*dt)*B;

    if(DYNAMIC_Q == 0)
    {
        Q.setIdentity();
        Q = Q*(2.947e-9f);
    }

    else
    {

    }

    R.setIdentity();
    R = R*(6.7625e-4f);

    //defining inner and outerpid. outer P loop will output target angular loop which will be input for inner loop which will track angular rate. 

    PIDControl outeryaw;
    PIDControl outerpitch;
    PIDControl outerroll;

    outeryaw.init_pid(0.8, 0, 0);
    outeryaw.set_maxclamp(80);
    outeryaw.set_minclamp(-80);

    outerpitch.init_pid(2, 0, 0);
    outerpitch.set_maxclamp(100);
    outerpitch.set_minclamp(-100);

    outerroll.init_pid(2.5, 0, 0);
    outerroll.set_maxclamp(100);
    outerroll.set_minclamp(-100);

    PIDControl inneryaw;
    PIDControl innerpitch;
    PIDControl innerroll;

    inneryaw.init_pid(1.0, 0.8, 0);
    inneryaw.set_maxclamp(200);
    inneryaw.set_minclamp(-200);
    inneryaw.set_integral_clamp(125);

    innerpitch.init_pid(1.6, 1.0, 0);
    innerpitch.set_maxclamp(400);
    innerpitch.set_minclamp(-400);
    innerpitch.set_integral_clamp(160);

    innerroll.init_pid(1.8, 1.2, 0);
    innerroll.set_maxclamp(400);
    innerroll.set_minclamp(-400);
    innerroll.set_integral_clamp(150);

    float rate_command_yaw = 0;
    float rate_command_pitch = 0;
    float rate_command_roll = 0;

    DShot rightf;
    DShot rightb;
    DShot leftf;
    DShot leftb;

    rightf.init_tx(GPIO_NUM_32); // should be 32
    rightf.init_encoder();
    
    rightb.init_tx(GPIO_NUM_27); // should be 27
    rightb.init_encoder();

    leftf.init_tx(GPIO_NUM_26); // should be 26
    leftf.init_encoder();

    leftb.init_tx(GPIO_NUM_33); // should be 33
    leftb.init_encoder();

    float rightf_throttle = 48;
    float leftf_throttle = 48;
    float rightb_throttle = 48;
    float leftb_throttle = 48;
    float roll_cmd = 0.0f;
    float pitch_cmd = 0.0f;
    float yaw_cmd = 0.0f;

    Control incoming_data = {};
    void* incoming_packet = &incoming_data;
    int16_t* ptr_to_convert;
    float roll_setpoint = 0;
    float pitch_setpoint = 0;
    int16_t thrust_cmd = 48;

    uint64_t t_1 = esp_timer_get_time();
    uint64_t t_2 = 0;

    uint64_t t_correction_1 = esp_timer_get_time();
    uint64_t t_correction_2 = t_correction_1;

    TickType_t last_wake = xTaskGetTickCount();
    uint64_t last_rx_time = esp_timer_get_time();

    float roll_trim = 1.0f;
    float pitch_trim = 1.0f;

    float clean_d[3] = {0, 0, 0};
    float past_clean_d[3] = {0, 0, 0};
    float past_w[3] = {0, 0, 0};

    bool heading_hold_status = false;
    float current_heading_hold = 0;
    float current_yaw = 0;

    Acknowledge packet;
    packet.p = 0;
    packet.r = 0;
    packet.pitch_setpoint = 0;
    packet.roll_setpoint = 0;

    bool ack_pending = 0;
    while(1)
    {
        t_2 = esp_timer_get_time();
        dt = (t_2 - t_1)*1e-6f;
        t_1 = t_2;

        //step 1 prediction
        kalman.update_mpu(yprm, w_b);

        B << 0, -w_b[0], -w_b[1], -w_b[2], 
             w_b[0], 0, w_b[2], -w_b[1], 
             w_b[1], -w_b[2], 0, w_b[0], 
             w_b[2], w_b[1], -w_b[0], 0;

        F = I + (0.5f*dt)*B;

        m_kp = F*m_k;
        S_kp = F*S_k*(F.transpose()) + Q;

        m_kp.normalize();

        
        //step 2 correction
        t_correction_1 = esp_timer_get_time();
        if(t_correction_1 - t_correction_2 >= 10000)
        {
            t_correction_2 = t_correction_1;
            // kalman.update_magnetometer(attitude_arr); 
            yaw_pred = atan2f(2.0f * (m_kp(0) * m_kp(3) + m_kp(1) * m_kp(2)), 1.0f - 2.0f * (m_kp(2) * m_kp(2) + m_kp(3) * m_kp(3)));

            K_k = (S_kp)*(S_kp + R).inverse();

            //step 3
            c_phi2 = cos((yprm[2] * 0.5f));
            s_phi2 = sin((yprm[2] * 0.5f));
        
            c_theta2 = cos((yprm[1] * 0.5f));
            s_theta2 = sin((yprm[1] * 0.5f));
        
            float c_psi2 = cosf(yaw_pred * 0.5f);
            float s_psi2 = sinf(yaw_pred * 0.5f);

            z_k << c_phi2 * c_theta2 * c_psi2 + s_phi2 * s_theta2 * s_psi2, 
                s_phi2 * c_theta2 * c_psi2 - c_phi2 * s_theta2 * s_psi2, 
                c_phi2 * s_theta2 * c_psi2 + s_phi2 * c_theta2 * s_psi2, 
                c_phi2 * c_theta2 * s_psi2 - s_phi2 * s_theta2 * c_psi2;

            if (m_kp.dot(z_k) < 0.0f) // double cover
            {
                z_k = -z_k;
            }

            m_k = m_kp + K_k*(z_k - m_kp);
            S_k = S_kp - K_k*S_kp;
            m_k.normalize();

            if(radio.data_ready_rx() == 1)
            {
                last_rx_time = esp_timer_get_time();
                radio.receive(incoming_packet, 48); // it will store the data at the pointer incomin packet
                ptr_to_convert = static_cast<int16_t*>(incoming_packet);

                thrust_cmd = ptr_to_convert[0];
                pitch_setpoint = (float)ptr_to_convert[1]/10.0f;
                roll_setpoint = (float)ptr_to_convert[2]/10.0f;

                if(ack_pending == 1)
                {
                    radio.switch_to_tx();
                    packet.p = ypr_estimate(1)*rad_deg;
                    packet.r = ypr_estimate(2)*rad_deg;
                    packet.pitch_setpoint = pitch_setpoint;
                    packet.roll_setpoint = roll_setpoint;
                    packet.t_ms = esp_timer_get_time()*1e-3;
                    void* ptr = &packet;
                    radio.transmit(0xA0, ptr, sizeof(packet)*8);
                    esp_rom_delay_us(400);
                    ack_pending = 0;
                    radio.switch_to_rx();
                }

                else
                {
                    ack_pending = 1;
                }

                
            }

            if(esp_timer_get_time() - last_rx_time > 500000)
            {
                thrust_cmd = 0;
            }
        }

        else
        {
            m_k = m_kp;
            m_k.normalize();
            S_k = S_kp;
        }
        
        float sinp = 2.0f * (m_k(0) * m_k(2) - m_k(3) * m_k(1));
        if(sinp > 1.0f) sinp = 1.0f;
        if(sinp < -1.0f) sinp = -1.0f;

        // Now PID only

        ypr_estimate << 
            atan2f(2.0f * (m_k(0) * m_k(3) + m_k(1) * m_k(2)), 1.0f - 2.0f * (m_k(2) * m_k(2) + m_k(3) * m_k(3))), 
            asinf(sinp), 
            atan2f(2.0f * (m_k(0) * m_k(1) + m_k(2) * m_k(3)), 1.0f - 2.0f * (m_k(1) * m_k(1) + m_k(2) * m_k(2)));

        if(thrust_cmd < 50)
        {
            outeryaw.reset();
            outerroll.reset();
            outerpitch.reset();

            inneryaw.reset();
            innerroll.reset();
            innerpitch.reset();

            yaw_cmd = 0;
            pitch_cmd = 0;
            roll_cmd = 0;

            rightf_throttle = 0;
            leftf_throttle = 0;
            rightb_throttle = 0;
            leftb_throttle = 0;

            clean_d[0] = 0;
            clean_d[1] = 0;
            clean_d[2] = 0;

            past_clean_d[0] = 0;
            past_clean_d[1] = 0;
            past_clean_d[2] = 0;

            past_w[0] = w_b[0];
            past_w[1] = w_b[1];
            past_w[2] = w_b[2];

            heading_hold_status = false;
        }

        else
        {
            bool allow_i = (thrust_cmd > 300);

            current_yaw = ypr_estimate(0)*rad_deg;

            if(heading_hold_status == false)
            {
                current_heading_hold = current_yaw;
                heading_hold_status = true;
            }

            float yaw_error = current_heading_hold - current_yaw;
            if(yaw_error > 180)
            {
                yaw_error = yaw_error - 360;
            }

            if(yaw_error < -180)
            {
                yaw_error = yaw_error + 360;
            }

            rate_command_yaw = outeryaw.compute_signal(0, yaw_error, dt, 0, false);
            rate_command_pitch = outerpitch.compute_signal(ypr_estimate(1)*rad_deg, pitch_setpoint + pitch_trim, dt, 0, false);
            rate_command_roll = outerroll.compute_signal(ypr_estimate(2)*rad_deg, roll_setpoint + roll_trim, dt, 0, false);

            clean_d[0] = innerroll.compute_clean_derivative(past_w[0]*rad_deg, w_b[0]*rad_deg, dt, past_clean_d[0], 30);
            clean_d[1] = innerpitch.compute_clean_derivative(past_w[1]*rad_deg, w_b[1]*rad_deg, dt, past_clean_d[1], 30);
            clean_d[2] = inneryaw.compute_clean_derivative(past_w[2]*rad_deg, w_b[2]*rad_deg, dt, past_clean_d[2], 30);

            yaw_cmd = inneryaw.compute_signal(w_b[2]*rad_deg, rate_command_yaw, dt, clean_d[2], allow_i); 
            pitch_cmd = innerpitch.compute_signal(w_b[1]*rad_deg, rate_command_pitch, dt, clean_d[1], allow_i); 
            roll_cmd = innerroll.compute_signal(w_b[0]*rad_deg, rate_command_roll, dt, clean_d[0], allow_i); 

            past_w[0] = w_b[0];
            past_w[1] = w_b[1];
            past_w[2] = w_b[2];

            past_clean_d[0] = clean_d[0];
            past_clean_d[1] = clean_d[1];
            past_clean_d[2] = clean_d[2];

            // acknowledge
            
            

            rightf_throttle = thrust_cmd + yaw_cmd - pitch_cmd - roll_cmd;
            leftf_throttle = thrust_cmd - yaw_cmd - pitch_cmd + roll_cmd;
            rightb_throttle = thrust_cmd - yaw_cmd + pitch_cmd - roll_cmd;
            leftb_throttle = thrust_cmd + yaw_cmd + pitch_cmd + roll_cmd;

            if(rightf_throttle < 50)
            {
                rightf_throttle = 50;
            }

            if(rightb_throttle < 50)
            {
                rightb_throttle = 50;
            }

            if(leftf_throttle < 50)
            {
                leftf_throttle = 50;
            }

            if(leftb_throttle < 50)
            {
                leftb_throttle = 50;
            }

            // max
            if(rightf_throttle > 2047)
            {
                rightf_throttle = 2047;
            }

            if(rightb_throttle > 2047)
            {
                rightb_throttle = 2047;
            }

            if(leftf_throttle > 2047)
            {
                leftf_throttle = 2047;
            }

            if(leftb_throttle > 2047)
            {
                leftb_throttle = 2047;
            }
        }
        
    //sending throttle
        rightf.send_throttle((uint16_t)rightf_throttle);
        rightb.send_throttle((uint16_t)rightb_throttle);
        leftf.send_throttle((uint16_t)leftf_throttle);
        leftb.send_throttle((uint16_t)leftb_throttle);

        rightf.wait_done();
        rightb.wait_done();
        leftf.wait_done();
        leftb.wait_done();

        /*
        static int print_counter = 0;
        if(print_counter++ > 100)
        {
            print_counter = 0;
            ESP_LOGI(TAG, "Pitch: %.2f  Roll: %.2f  Yaw: %.2f, dt: %.4f, roll_cmd: %.2f, inner loop out: %.2f", ypr_estimate(1) * (180.0 / M_PI), ypr_estimate(2) * 180/M_PI, ypr_estimate(0) * 180/M_PI, dt, roll_cmd, rate_command_roll);
        }
        */
        
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
    }
}

