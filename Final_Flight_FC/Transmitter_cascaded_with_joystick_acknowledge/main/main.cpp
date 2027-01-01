#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char* tag = "balls";
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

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
        gpio_set_level(GPIO_NUM_4, 0);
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
        config(0x20, 0x04, 0x00); // auto retransmit off
        config(0x20, 0x07, 0x70); // Clear all flags this is the status register
        config(0x20, 0x00, 0x7E); // PWR_UP + TX mode + 1-byte CRC
        esp_rom_delay_us(2000);   // settling time
    }

    void switch_to_tx()
    {
        gpio_set_level(GPIO_NUM_4, 0);
        config(0x20, 0x00, 0x7E); // ptx 2 byte crc
        config(0x20, 0x07, 0x70); // Clear al fllags this is the status register
    }

    void initialise_rx()
    {
        config(0x20, 0x06, 0x07);
        config(0x20, 0x01, 0x00); // Auto Ack disabled on all pipes 
        config(0x20, 0x07, 0x70); // clear flags this is the status register
        config(0x20, 0x00, 0x7F); // PWR_UP + RX mode + 1-byte CRC
        esp_rom_delay_us(2000);

        config(0x20, 0x11, 0x14); // 20 byte struct receive

        taskENTER_CRITICAL(&mux);
        gpio_set_level(GPIO_NUM_4, 1);
        taskEXIT_CRITICAL(&mux);
        esp_rom_delay_us(130);
    }

    void switch_to_rx()
    {
        gpio_set_level(GPIO_NUM_4, 0);
        config(0xE2, 0x00, 0x00); // flushes rx
        config(0x20, 0x00, 0x7F); // PWR_UP + RX mode + 2-byte CRC
        config(0x20, 0x07, 0x70); // clear flags this is the status register
        config(0x20, 0x11, 0x14); // 20 byte ack packet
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

    void transmit(uint8_t address, Control &packet) // broadcasts int32 data
    {
        config(0x20, 0x07, 0x30); // clear TX_DS and MAX_RT before sending
        config(0xE1, 0x00, 0x00);

        spi_transaction_t t = {};
        t.addr = address;
        t.tx_buffer = &packet;
        t.length = sizeof(packet)*8;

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

static int16_t map_joystick_tenths_deg(int raw, int deadzone = 137)
{
    if (raw < 0) raw = 0;
    else if (raw > 4095) raw = 4095;

    int centered = raw - 2048;

    if (centered > -deadzone && centered < deadzone) {
        return 0;
    }

    int16_t tenths = 0;
    if (centered > 0) {
        tenths = static_cast<int16_t>(((centered - deadzone) * 150) / (2047 - deadzone));
    } else {
        tenths = static_cast<int16_t>(((centered + deadzone) * 150) / (2048 - deadzone));
    }

    if (tenths > -10 && tenths < 10) {
        return 0;
    }

    return tenths;
}


extern "C" void app_main(void)
{
    spi_device_handle_t radio_handle;
    SPI_MANAGER spi_manager;
    spi_manager.initialise(radio_handle);

    Radio radio;
    radio.set_device_handle(radio_handle);
    radio.initialise_tx();

    adc_oneshot_unit_handle_t adc1_handle;
    adc_oneshot_unit_init_cfg_t init_conf_x = {};
    init_conf_x.unit_id = ADC_UNIT_1;
    adc_oneshot_new_unit(&init_conf_x, &adc1_handle);

    adc_oneshot_chan_cfg_t chnl_conf = {};
    chnl_conf.bitwidth = ADC_BITWIDTH_12;
    chnl_conf.atten = ADC_ATTEN_DB_12;

    adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_6, &chnl_conf);
    adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_7, &chnl_conf);
    adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_4, &chnl_conf);

    Control packet = {};
    packet.throttle = 48;
    packet.pitch_setpoint = 0;
    packet.roll_setpoint = 0;

    int raw_throttle = 0;
    int raw_pitch = 0;
    int raw_roll = 0;

    Acknowledge ack = {};
    ack.p = 0;
    ack.r = 0;
    ack.pitch_setpoint = 0;
    ack.roll_setpoint = 0;
    ack.t_ms = 0;

    void* ack_packet = &ack;

    ESP_LOGI(tag, "Starting transmission.");

    while (1)
    {
        // Read raw joystick value
        adc_oneshot_read(adc1_handle, ADC_CHANNEL_6, &raw_throttle);
        adc_oneshot_read(adc1_handle, ADC_CHANNEL_7, &raw_roll);
        adc_oneshot_read(adc1_handle, ADC_CHANNEL_4, &raw_pitch);

        // Clamp ADC reading to [0, 4095]
        if (raw_throttle < 0) {
            raw_throttle = 0;
        } else if (raw_throttle > 4095) {
            raw_throttle = 4095;
        }

        packet.throttle = static_cast<int16_t>(48 + (raw_throttle * 1152) / 4095);
        packet.pitch_setpoint = -map_joystick_tenths_deg(raw_pitch);
        packet.roll_setpoint = -map_joystick_tenths_deg(raw_roll);

        radio.transmit(0xA0, packet);
        esp_rom_delay_us(400);
        radio.switch_to_rx();
        TickType_t last_transmit = xTaskGetTickCount();
        int64_t last_transmit_time = esp_timer_get_time();
        while(esp_timer_get_time() - last_transmit_time < 10000)
        {
            if(radio.data_ready_rx() == 1)
            {
                radio.receive(ack_packet, sizeof(ack)*8);
                ESP_LOGI(tag, "Pitch Setpoint: %.2f, Roll Setpoint: %.2f, Pitch: %.2f, Roll: %.2f, t_ms: %lu", ack.pitch_setpoint, ack.roll_setpoint, ack.p, ack.r, ack.t_ms);
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        radio.switch_to_tx();
        vTaskDelayUntil(&last_transmit, pdMS_TO_TICKS(10));

    }
}




