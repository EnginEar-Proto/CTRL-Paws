#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "led_strip.h"
#include "esp_now.h"
#include "driver/i2c_master.h"
#include <math.h>
#include "esp_wifi.h"
#include <memory.h>
#include "nvs_flash.h"
#include "soc/adc_channel.h"
#include "hal/adc_types.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "driver/gpio.h"

#define MAX_STACK_SIZE (2500)
#define MAX_LED_COUNT (9)
#define BRIGHTNESS (80)
#define IS_LEFT 0

static const gpio_num_t i2c_intr_pin = GPIO_NUM_18;
static const gpio_num_t btn0_intr_pin = GPIO_NUM_18;
static const gpio_num_t btn1_intr_pin = GPIO_NUM_18;
static const gpio_num_t btn2_intr_pin = GPIO_NUM_18;
static const gpio_num_t btn3_intr_pin = GPIO_NUM_18;
static const gpio_num_t btn4_intr_pin = GPIO_NUM_18;
static const gpio_num_t btn5_intr_pin = GPIO_NUM_18;
static bool is_charging = false;
static QueueHandle_t interrupt_queue;
static i2c_master_dev_handle_t ip5306_dev;
static uint8_t indicator_leds_num = MAX_LED_COUNT;
static const uint16_t max_cell_adc_count = 3909u;
static const uint16_t min_cell_adc_count = 2327u;
static const uint8_t adc_out_per_step = (max_cell_adc_count - min_cell_adc_count) / 10;

static uint8_t controller_mac[6] = {
    0x10,0xB4,0x1D,0xCF,0xCC,0xC4
};

static const led_strip_config_t strip_config = {
    .led_model = LED_MODEL_WS2812,
    .max_leds = MAX_LED_COUNT,
    .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    .strip_gpio_num = GPIO_NUM_0,
    .flags.invert_out = false
};

static const led_strip_rmt_config_t rmt_config = {
    .clk_src = RMT_CLK_SRC_DEFAULT,
    .resolution_hz = 10000000,
    .flags.with_dma = false,
};

static led_strip_handle_t led_strip;

static const i2c_port_num_t i2c_port = -1;
static const gpio_num_t i2c_sda_pin = GPIO_NUM_3;
static const gpio_num_t i2c_scl_pin = GPIO_NUM_19;
static const uint8_t i2c_glitch_ignore_cnt = 7;
static const uint16_t ip5306_addr = 0x75;
static const uint32_t ip5306_scl_speed_hz = 100000;
//static const uint32_t sleep_time_ms = 1000;
static adc_oneshot_unit_handle_t adc2_handle;
static adc_cali_handle_t adc2_cali_handle;


static uint8_t gamma8(uint8_t x)
{
    return (uint8_t)(powf(x / 255.0f, 2.2f) * 255.0f + 0.5f);
}

void turnoff_adc2_pin(){
    esp_err_t esp_ret = adc_oneshot_del_unit(adc2_handle);
    if(esp_ret != ESP_OK){
        printf("Failed to deinitialize ADC2 pin");
        abort();
    }
}

// Draws a transgender flag. Request from Apollo.
void set_charge_pixels(uint8_t pixel_cnt, uint8_t delay_ms){
    for(uint8_t i = 0u; i < pixel_cnt; i++){
        if(i % 2 == 1){
            led_strip_set_pixel(led_strip, i,
                gamma8((245 * BRIGHTNESS) / 255), 
                gamma8((169 * BRIGHTNESS) / 255), 
                gamma8((184 * BRIGHTNESS) / 255)
            );
        }
        else if(i % (MAX_LED_COUNT - 1) == 0){
            led_strip_set_pixel(led_strip, i, 
                gamma8((91 * BRIGHTNESS) / 255),
                gamma8((206 * BRIGHTNESS) / 255),
                gamma8((250 * BRIGHTNESS) / 255)
            );
        }
        else{
            led_strip_set_pixel_hsv(led_strip, i,
                gamma8((255 * BRIGHTNESS) / 255),
                gamma8((255 * BRIGHTNESS) / 255),
                gamma8((255 * BRIGHTNESS) / 255)
            );
        }
        led_strip_refresh(led_strip);
        vTaskDelay(delay_ms / portTICK_PERIOD_MS);
    }
}

void setup_ip5306_i2c(void *pvParams){
    esp_err_t esp_ret;
    i2c_master_bus_handle_t i2c_bus;
    
    i2c_master_bus_config_t bus_config = {
        .i2c_port = i2c_port,
        .glitch_ignore_cnt = i2c_glitch_ignore_cnt,
        .scl_io_num = i2c_scl_pin,
        .sda_io_num = i2c_sda_pin,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .flags.enable_internal_pullup = false
    };

    esp_ret = i2c_new_master_bus(&bus_config, &i2c_bus);

    if(esp_ret != ESP_OK){
        printf("Error: Failed to initialize I2C bus\r\n");
        abort();
    }

    i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_7,
        .device_address = ip5306_addr,
        .scl_speed_hz = ip5306_scl_speed_hz
    };

    esp_ret = i2c_master_bus_add_device(i2c_bus, &device_config, &ip5306_dev);
    if(esp_ret != ESP_OK){
        printf("Error: Failed to initialize I2C device\r\n");
        abort();
    }

    vTaskDelete(NULL);
}

void setup_wifi_station(){
    esp_err_t esp_ret;
    wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();

    //turnoff_adc2_pin();

    esp_ret = esp_netif_init();
    if(esp_ret != ESP_OK){
        printf("Failed to initialize NETIF");
        abort();
    }
    esp_event_loop_create_default();

    esp_ret = esp_wifi_init(&wifi_config);
    if(esp_ret != ESP_OK){
        printf("Failed to initialize WiFi Station");
        abort();
    }
    esp_ret = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_ret = esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    esp_ret = esp_wifi_set_channel(128, WIFI_SECOND_CHAN_NONE);

    esp_ret = esp_wifi_set_mode(WIFI_MODE_STA);
    if(esp_ret != ESP_OK){
        printf("Failed to set WiFi to station mode");
        abort();
    }

    esp_ret = esp_wifi_start();
    
    if(esp_ret != ESP_OK){
        switch (esp_ret)
        {
        case ESP_ERR_WIFI_NOT_INIT:
            printf("Failed to initialize WiFi Station due to lack of esp_wifi_init");
            break;
        case ESP_ERR_INVALID_ARG:
            printf("Failed to initialize WiFi Station due to invalid argument");
            break;
        case ESP_ERR_NO_MEM:
            printf("Failed to initialize WiFi Station due to lack of memory");
            break;
        case ESP_ERR_WIFI_CONN:
            printf("Failed to initialize WiFi Station due to wrong STA block");
            break;
        default:
            printf("Failed to initialize WiFi Station due to unknown block config");
            break;
        }
        abort();
    }
}

void turn_off_wifi(){
    esp_err_t esp_ret;

    esp_ret = esp_wifi_deinit();
    if(esp_ret != ESP_OK){
        printf("Failed to deinitialize WiFi");
        abort();
    }
}

void setup_esp_now(void *pvParams){
    esp_err_t esp_ret;

    setup_wifi_station();

    esp_ret = esp_now_init();
    if(esp_ret != ESP_OK){
        printf("Failed to initalize ESP NOW");
        abort();
    }

    esp_now_peer_info_t *controller_info = malloc(sizeof(esp_now_peer_info_t));
    controller_info->encrypt = true;
    controller_info->ifidx = WIFI_IF_STA;
    controller_info->channel = 0;
    memcpy(controller_info->peer_addr, controller_mac, sizeof(controller_mac));

    esp_now_add_peer(controller_info);
    free(controller_info);
    
    vTaskDelete(NULL);
}

void setup_led_strip(void *pvParams){
    esp_err_t esp_ret;
    
    esp_ret = led_strip_new_rmt_device(&strip_config, &rmt_config, &led_strip);
    if(esp_ret != ESP_OK){
        printf("Failed to initialize LED strip");
        abort();
    }

    esp_ret = led_strip_clear(led_strip);
    if(esp_ret != ESP_OK){
        printf("Failed to clear LED strip");
        abort();
    }
    
    set_charge_pixels(MAX_LED_COUNT, 100u);

    vTaskDelete(NULL);
}

void setup_adc2_pin(){
    esp_err_t esp_ret;

    const adc_oneshot_unit_init_cfg_t adc_init_config = {
        .clk_src = ADC_DIGI_CLK_SRC_APB,
        .unit_id = ADC_UNIT_2,
    };

    esp_ret = adc_oneshot_new_unit(&adc_init_config, &adc2_handle);
    if(esp_ret != ESP_OK){
        printf("Failed to initialize ADC unit");
        abort();
    }

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_6,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };

    esp_ret = adc_oneshot_config_channel(adc2_handle, ADC_CHANNEL_0, &channel_config);
    if(esp_ret != ESP_OK){
        printf("Failed to configure ADC channel");
        abort();
    }

    const adc_cali_curve_fitting_config_t curve_fitting_config = {
        .atten = ADC_ATTEN_DB_6,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .chan = ADC_CHANNEL_0,
        .unit_id = ADC_UNIT_2
    };

    esp_ret = adc_cali_create_scheme_curve_fitting(&curve_fitting_config, &adc2_cali_handle);
    if(esp_ret != ESP_OK){
        printf("Failed to configure ADC calibaration");
        abort();
    }
}

void on_charger_connected_cb(void *pvParams){
    // Init ADC2 and assign pin with attunation
    setup_adc2_pin();
    int adc_out = 0;

    do{
        adc_oneshot_read(adc2_handle, ADC_CHANNEL_0, &adc_out);

        indicator_leds_num = MAX((adc_out - min_cell_adc_count) / adc_out_per_step - 1, MAX_LED_COUNT);

        set_charge_pixels(indicator_leds_num, 0u);

        printf("Voltage read on GPIO-ADC2: %d", adc_out);
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }while(is_charging);

    vTaskDelete(NULL);
}

void on_charger_disconnected_cb(void *pvParams){
    xTaskCreate(
         setup_esp_now,
         "ESPNOW setup",
         MAX_STACK_SIZE,
         NULL,
         1,
         NULL
    );

    vTaskDelete(NULL);
}

void charger_intr_handler(void *params){
    if(is_charging){
        is_charging = false;
        xTaskCreate(
            on_charger_disconnected_cb,
            "Charger disconnected",
            MAX_STACK_SIZE,
            NULL,
            1,
            NULL
        );
    }else{
        esp_now_deinit();
        turn_off_wifi();
        is_charging = true;
        xTaskCreate(
            on_charger_connected_cb,
            "Charger connected",
            MAX_STACK_SIZE,
            NULL,
            1,
            NULL
        );
    }
}

esp_err_t send_ctrl_msg(int emotion_id){
    esp_err_t esp_ret = ESP_OK;
    if(!esp_now_is_peer_exist(controller_mac)){
        printf("Peer doesn't exist");
        return esp_ret;
    }

    uint8_t tx_data = (uint8_t)(emotion_id << 24);

    esp_ret = esp_now_send(controller_mac, &tx_data, sizeof(uint8_t));
    if(esp_ret != ESP_OK){
        printf("Failed to send message");
        return esp_ret;
    }

    return esp_ret;
}

void btn_intr_handler(void *btn_num){
    printf("Button pressed");
    send_ctrl_msg(IS_LEFT ? (int)btn_num : (int)btn_num + 6);

    vTaskDelete(NULL);
}

void register_intrs(void *pvParams){
    const gpio_num_t intr_pins[7] = {
        i2c_intr_pin,
        btn0_intr_pin,
        btn1_intr_pin,
        btn2_intr_pin,
        btn3_intr_pin,
        btn4_intr_pin,
        btn5_intr_pin,
    };

    gpio_install_isr_service(0);

    for(int i = 0; i < (int)(sizeof(intr_pins) / sizeof(gpio_num_t)); i++){
        gpio_set_direction(intr_pins[i], GPIO_MODE_INPUT);

        gpio_intr_enable(intr_pins[i]);
        gpio_set_intr_type(intr_pins[i], GPIO_INTR_NEGEDGE);
    }

    
    // Setting up isr_handler for I2C charger connection
    gpio_set_intr_type(i2c_intr_pin, GPIO_INTR_NEGEDGE);
    gpio_isr_handler_add(i2c_intr_pin, charger_intr_handler, NULL);

    // Setting different handler for buttons GPIOs
    for(int i = 1; i < (int)(sizeof(intr_pins) / sizeof(gpio_num_t)); i++){
        gpio_isr_handler_add(intr_pins[i], btn_intr_handler, (void *)i);
    }

    vTaskDelete(NULL);
}

void check_charging_state(void *pvParams){
    esp_err_t esp_ret;
    uint8_t rcv;
    uint8_t charge_en_reg = 0x73;

    esp_ret = i2c_master_transmit_receive(ip5306_dev, &charge_en_reg, sizeof(uint8_t), &rcv, sizeof(uint8_t), -1);
    if(esp_ret != ESP_OK){
        printf("I2C Read operation failed on %02x device at %02x register", ip5306_addr, charge_en_reg);
        return;
    }

    is_charging = (rcv == 0u);

    vTaskDelete(NULL);
}

void app_main() {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK( nvs_flash_erase() );
        ret = nvs_flash_init();
    }

    xTaskCreate(
         setup_esp_now,
         "ESPNOW setup",
         MAX_STACK_SIZE,
         NULL,
         1,
         NULL
    );

    printf("Successfull init");

    xTaskCreate(
        setup_led_strip,
        "LED setup",
        MAX_STACK_SIZE,
        NULL,
        1,
        NULL
   );

    xTaskCreate(
        setup_ip5306_i2c,
        "Set up I2C",
        MAX_STACK_SIZE,
        NULL,
        1,
        NULL
    );

    interrupt_queue = xQueueCreate(6, sizeof(uint8_t));

    xTaskCreate(
        register_intrs,
        "Register interrupts",
        MAX_STACK_SIZE,
        NULL,
        1,
        NULL
    );

    xTaskCreate(
        check_charging_state,
        "Check chraging state",
        MAX_STACK_SIZE,
        NULL,
        1,
        NULL
    );

    // vTaskDelay(200 / portTICK_PERIOD_MS);

    // // Entering charging state on startup for dispalying the actual charge of the connected cell, then finish task if the cell is not de facto charging.
    // xTaskCreate(
    //     on_charger_connected_cb,
    //     "Enter charging state",
    //     MAX_STACK_SIZE,
    //     NULL,
    //     1,
    //     NULL
    // );

    // vTaskDelay(200 / portTICK_PERIOD_MS);
}