#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "esp_nimble_hci.h"

static const char *TAG="LAB4";

#define HORA 15
#define MINUTOS 54
#define SEGUNDOS 0

#define LED_RED 27
#define LED_GREEN 14
#define LED_BLUE 33
#define BUZZER 17

#define I2C_PORT I2C_NUM_0
#define SDA_PIN 21
#define SCL_PIN 22
#define I2C_FREQ 100000
#define LCD_ADDR 0x27
#define DS1307_ADDR 0x68

#define LCD_RS 0x01
#define LCD_EN 0x04
#define LCD_BL 0x08

#define RC522_MISO 19
#define RC522_MOSI 23
#define RC522_SCK 18
#define RC522_CS 5
#define RC522_RST 4

#define REG_COMMAND 0x01
#define REG_COM_IRQ 0x04
#define REG_FIFO_DATA 0x09
#define REG_FIFO_LEVEL 0x0A
#define REG_BIT_FRAMING 0x0D
#define REG_TX_CONTROL 0x14
#define REG_MODE 0x11
#define REG_TX_ASK 0x15
#define REG_T_MODE 0x2A
#define REG_T_PRESCALER 0x2B
#define REG_T_RELOAD_H 0x2C
#define REG_T_RELOAD_L 0x2D

#define CMD_IDLE 0x00
#define CMD_TRANSCEIVE 0x0C
#define CMD_SOFT_RESET 0x0F

#define PICC_REQA 0x26
#define PICC_ANTICOLL 0x93

#define DEVICE_NAME "PanelHMI"

typedef enum{
    ESTADO_BLOQUEADO,
    ESTADO_ACTIVO
}estado_t;

static estado_t estado=ESTADO_BLOQUEADO;
static uint8_t ble_addr_type;
static spi_device_handle_t rc522_spi;

static char mensaje_ble[17]="";
static char mensaje_hora[10]="";
static char hora_actual[10]="00:00:00";
static bool hay_mensaje=false;

uint8_t uid_autorizado[4]={0xD9,0x00,0xE3,0x56};

static const ble_uuid128_t nus_service_uuid=BLE_UUID128_INIT(
    0x9E,0xCA,0xDC,0x24,
    0x0E,0xE5,
    0xA9,0xE0,
    0x93,0xF3,
    0xA3,0xB5,
    0x01,0x00,
    0x40,0x6E
);

static const ble_uuid128_t nus_rx_uuid=BLE_UUID128_INIT(
    0x9E,0xCA,0xDC,0x24,
    0x0E,0xE5,
    0xA9,0xE0,
    0x93,0xF3,
    0xA3,0xB5,
    0x02,0x00,
    0x40,0x6E
);

static void lcd_write_i2c(uint8_t data){
    i2c_cmd_handle_t cmd=i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd,(LCD_ADDR<<1)|I2C_MASTER_WRITE,true);
    i2c_master_write_byte(cmd,data|LCD_BL,true);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_PORT,cmd,pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
}

static void lcd_pulse(uint8_t data){
    lcd_write_i2c(data);
    esp_rom_delay_us(1);
    lcd_write_i2c(data|LCD_EN);
    esp_rom_delay_us(1);
    lcd_write_i2c(data&~LCD_EN);
    esp_rom_delay_us(50);
}

static void lcd_write4(uint8_t nibble,uint8_t mode){
    uint8_t data=(nibble<<4);
    if(mode)data|=LCD_RS;
    lcd_pulse(data);
}

static void lcd_send(uint8_t value,uint8_t mode){
    lcd_write4(value>>4,mode);
    lcd_write4(value&0x0F,mode);
}

static void lcd_cmd(uint8_t cmd){
    lcd_send(cmd,0);
    if(cmd==0x01||cmd==0x02)
        vTaskDelay(pdMS_TO_TICKS(5));
}

static void lcd_data(char c){
    lcd_send((uint8_t)c,1);
}

static void lcd_init(void){
    vTaskDelay(pdMS_TO_TICKS(100));
    lcd_write4(0x03,0);vTaskDelay(pdMS_TO_TICKS(10));
    lcd_write4(0x03,0);vTaskDelay(pdMS_TO_TICKS(10));
    lcd_write4(0x03,0);vTaskDelay(pdMS_TO_TICKS(10));
    lcd_write4(0x02,0);

    lcd_cmd(0x28);
    lcd_cmd(0x0C);
    lcd_cmd(0x06);
    lcd_cmd(0x01);

    ESP_LOGI(TAG,"LCD OK");
}

static void lcd_cursor(uint8_t col,uint8_t row){
    uint8_t rows[]={0x00,0x40};
    lcd_cmd(0x80|(col+rows[row]));
}

static void lcd_print_line(uint8_t row,const char *text){
    char buf[17];
    snprintf(buf,sizeof(buf),"%-16.16s",text);
    lcd_cursor(0,row);
    for(int i=0;i<16;i++)lcd_data(buf[i]);
}

static uint8_t dec_to_bcd(uint8_t val){
    return ((val/10)<<4)|(val%10);
}

static int bcd_to_dec(uint8_t val){
    return ((val>>4)*10)+(val&0x0F);
}

static void rtc_set_time(uint8_t hour,uint8_t min,uint8_t sec){
    uint8_t data[8];

    data[0]=0x00;
    data[1]=dec_to_bcd(sec);
    data[2]=dec_to_bcd(min);
    data[3]=dec_to_bcd(hour);
    data[4]=1;
    data[5]=1;
    data[6]=1;
    data[7]=25;

    i2c_cmd_handle_t cmd=i2c_cmd_link_create();

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd,(DS1307_ADDR<<1)|I2C_MASTER_WRITE,true);
    i2c_master_write(cmd,data,8,true);
    i2c_master_stop(cmd);

    i2c_master_cmd_begin(I2C_PORT,cmd,pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
}

static void rtc_get_time(char *buffer){
    uint8_t reg=0x00;
    uint8_t data[3];

    i2c_master_write_read_device(
        I2C_PORT,
        DS1307_ADDR,
        &reg,
        1,
        data,
        3,
        pdMS_TO_TICKS(100)
    );

    int sec=bcd_to_dec(data[0]&0x7F);
    int min=bcd_to_dec(data[1]);
    int hour=bcd_to_dec(data[2]&0x3F);

    snprintf(buffer,10,"%02d:%02d:%02d",hour,min,sec);
}

static void leds_off(void){
    gpio_set_level(LED_RED,0);
    gpio_set_level(LED_GREEN,0);
    gpio_set_level(LED_BLUE,0);
}

static void estado_bloqueado(void){
    estado=ESTADO_BLOQUEADO;
    leds_off();
    gpio_set_level(LED_RED,1);

    lcd_print_line(0,"Panel bloqueado");
    lcd_print_line(1,"Acerque cred.");
}

static void rc522_write(uint8_t reg,uint8_t val){
    uint8_t tx[2]={(reg<<1)&0x7E,val};

    spi_transaction_t t={
        .length=16,
        .tx_buffer=tx
    };

    spi_device_transmit(rc522_spi,&t);
}

static uint8_t rc522_read(uint8_t reg){
    uint8_t tx[2]={((reg<<1)&0x7E)|0x80,0};
    uint8_t rx[2];

    spi_transaction_t t={
        .length=16,
        .tx_buffer=tx,
        .rx_buffer=rx
    };

    spi_device_transmit(rc522_spi,&t);

    return rx[1];
}

static void rc522_set_bitmask(uint8_t reg,uint8_t mask){
    rc522_write(reg,rc522_read(reg)|mask);
}

static void rc522_init(void){
    spi_bus_config_t buscfg={
        .miso_io_num=RC522_MISO,
        .mosi_io_num=RC522_MOSI,
        .sclk_io_num=RC522_SCK,
        .quadwp_io_num=-1,
        .quadhd_io_num=-1
    };

    spi_bus_initialize(SPI2_HOST,&buscfg,SPI_DMA_CH_AUTO);

    spi_device_interface_config_t devcfg={
        .clock_speed_hz=1000000,
        .mode=0,
        .spics_io_num=RC522_CS,
        .queue_size=1
    };

    spi_bus_add_device(SPI2_HOST,&devcfg,&rc522_spi);

    gpio_set_direction(RC522_RST,GPIO_MODE_OUTPUT);
    gpio_set_level(RC522_RST,1);

    rc522_write(REG_COMMAND,CMD_SOFT_RESET);
    vTaskDelay(pdMS_TO_TICKS(50));

    rc522_write(REG_T_MODE,0x8D);
    rc522_write(REG_T_PRESCALER,0x3E);
    rc522_write(REG_T_RELOAD_L,30);
    rc522_write(REG_T_RELOAD_H,0);
    rc522_write(REG_TX_ASK,0x40);
    rc522_write(REG_MODE,0x3D);

    rc522_set_bitmask(REG_TX_CONTROL,0x03);

    ESP_LOGI(TAG,"RC522 OK");
}

static bool rc522_request(void){
    rc522_write(REG_BIT_FRAMING,0x07);
    rc522_write(REG_COMMAND,CMD_IDLE);
    rc522_write(REG_FIFO_LEVEL,0x80);
    rc522_write(REG_FIFO_DATA,PICC_REQA);
    rc522_write(REG_COMMAND,CMD_TRANSCEIVE);

    rc522_set_bitmask(REG_BIT_FRAMING,0x80);

    vTaskDelay(pdMS_TO_TICKS(30));

    return (rc522_read(REG_COM_IRQ)&0x20);
}

static bool rc522_get_uid(uint8_t *uid){
    rc522_write(REG_BIT_FRAMING,0x00);
    rc522_write(REG_COMMAND,CMD_IDLE);
    rc522_write(REG_FIFO_LEVEL,0x80);

    rc522_write(REG_FIFO_DATA,PICC_ANTICOLL);
    rc522_write(REG_FIFO_DATA,0x20);

    rc522_write(REG_COMMAND,CMD_TRANSCEIVE);

    rc522_set_bitmask(REG_BIT_FRAMING,0x80);

    vTaskDelay(pdMS_TO_TICKS(30));

    uint8_t len=rc522_read(REG_FIFO_LEVEL);

    if(len<5)return false;

    for(int i=0;i<4;i++)
        uid[i]=rc522_read(REG_FIFO_DATA);

    return true;
}

static void task_reloj(void *arg){
    while(1){

        rtc_get_time(hora_actual);

        if(estado==ESTADO_ACTIVO){

            if(hay_mensaje)
                lcd_print_line(0,mensaje_ble);
            else
                lcd_print_line(0,"Sin mensajes");

            lcd_print_line(1,hora_actual);
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static int ble_rx_callback(
    uint16_t conn_handle,
    uint16_t attr_handle,
    struct ble_gatt_access_ctxt *ctxt,
    void *arg
){
    if(estado!=ESTADO_ACTIVO)
        return 0;

    char data[17];

    int len=OS_MBUF_PKTLEN(ctxt->om);

    if(len>16)len=16;

    os_mbuf_copydata(ctxt->om,0,len,data);

    data[len]='\0';

    strncpy(mensaje_ble,data,16);
    mensaje_ble[16]='\0';

    strncpy(mensaje_hora,hora_actual,sizeof(mensaje_hora));

    hay_mensaje=true;

    lcd_print_line(0,mensaje_ble);
    lcd_print_line(1,mensaje_hora);

    ESP_LOGI(TAG,"BLE [%s]: %s",mensaje_hora,mensaje_ble);

    return 0;
}

static const struct ble_gatt_svc_def gatt_svcs[]={
    {
        .type=BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid=&nus_service_uuid.u,

        .characteristics=(struct ble_gatt_chr_def[]){
            {
                .uuid=&nus_rx_uuid.u,
                .access_cb=ble_rx_callback,
                .flags=BLE_GATT_CHR_F_WRITE|
                       BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {0}
        }
    },
    {0}
};

static int ble_gap_event(struct ble_gap_event *event,void *arg){
    switch(event->type){

        case BLE_GAP_EVENT_CONNECT:
            ESP_LOGI(TAG,"BLE conectado");
            return 0;

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG,"BLE desconectado");
            return 0;

        default:
            return 0;
    }
}

static void ble_app_advertise(void){
    struct ble_hs_adv_fields fields;

    memset(&fields,0,sizeof(fields));

    fields.flags=BLE_HS_ADV_F_DISC_GEN|
                 BLE_HS_ADV_F_BREDR_UNSUP;

    fields.name=(uint8_t *)DEVICE_NAME;
    fields.name_len=strlen(DEVICE_NAME);
    fields.name_is_complete=1;

    ble_gap_adv_set_fields(&fields);

    struct ble_gap_adv_params adv_params;

    memset(&adv_params,0,sizeof(adv_params));

    adv_params.conn_mode=BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode=BLE_GAP_DISC_MODE_GEN;

    ble_gap_adv_start(
        ble_addr_type,
        NULL,
        BLE_HS_FOREVER,
        &adv_params,
        ble_gap_event,
        NULL
    );
}

static void ble_on_sync(void){
    ble_hs_id_infer_auto(0,&ble_addr_type);
    ble_app_advertise();
}

static void ble_host_task(void *param){
    nimble_port_run();
}

static void ble_init(void){
    esp_nimble_hci_init();

    nimble_port_init();

    ble_svc_gap_init();
    ble_svc_gatt_init();

    ble_svc_gap_device_name_set(DEVICE_NAME);

    ble_gatts_count_cfg(gatt_svcs);
    ble_gatts_add_svcs(gatt_svcs);

    ble_hs_cfg.sync_cb=ble_on_sync;

    nimble_port_freertos_init(ble_host_task);

    ESP_LOGI(TAG,"BLE OK");
}

void app_main(void){
    ESP_LOGI(TAG,"INICIANDO");

    nvs_flash_init();

    gpio_set_direction(LED_RED,GPIO_MODE_OUTPUT);
    gpio_set_direction(LED_GREEN,GPIO_MODE_OUTPUT);
    gpio_set_direction(LED_BLUE,GPIO_MODE_OUTPUT);
    gpio_set_direction(BUZZER,GPIO_MODE_OUTPUT);

    leds_off();

    i2c_config_t i2c_cfg={
        .mode=I2C_MODE_MASTER,
        .sda_io_num=SDA_PIN,
        .scl_io_num=SCL_PIN,
        .sda_pullup_en=GPIO_PULLUP_ENABLE,
        .scl_pullup_en=GPIO_PULLUP_ENABLE,
        .master.clk_speed=I2C_FREQ,
    };

    i2c_param_config(I2C_PORT,&i2c_cfg);

    i2c_driver_install(
        I2C_PORT,
        I2C_MODE_MASTER,
        0,
        0,
        0
    );

    lcd_init();

    rc522_init();

    rtc_set_time(HORA,MINUTOS,SEGUNDOS);

    ble_init();

    xTaskCreate(task_reloj,"reloj",2048,NULL,3,NULL);

    estado_bloqueado();

    uint8_t uid[4];

    while(1){

        if(rc522_request()){

            if(rc522_get_uid(uid)){

                ESP_LOGI(
                    TAG,
                    "UID: %02X %02X %02X %02X",
                    uid[0],
                    uid[1],
                    uid[2],
                    uid[3]
                );

                bool autorizado=true;

                for(int i=0;i<4;i++){
                    if(uid[i]!=uid_autorizado[i])
                        autorizado=false;
                }

                if(autorizado&&estado==ESTADO_BLOQUEADO){

                    estado=ESTADO_ACTIVO;

                    hay_mensaje=false;

                    leds_off();

                    gpio_set_level(LED_GREEN,1);

                    gpio_set_level(BUZZER,1);
                    vTaskDelay(pdMS_TO_TICKS(500));
                    gpio_set_level(BUZZER,0);

                    lcd_print_line(0,"Acceso conced.");
                    lcd_print_line(1,hora_actual);

                    vTaskDelay(pdMS_TO_TICKS(1000));

                    gpio_set_level(LED_GREEN,0);
                    gpio_set_level(LED_BLUE,1);

                    lcd_print_line(0,"Sin mensajes");
                    lcd_print_line(1,hora_actual);

                }else if(autorizado&&estado==ESTADO_ACTIVO){

                    gpio_set_level(BUZZER,1);
                    vTaskDelay(pdMS_TO_TICKS(500));
                    gpio_set_level(BUZZER,0);

                    estado_bloqueado();

                }else{

                    lcd_print_line(0,"Acceso deneg.");
                    lcd_print_line(1,"UID invalido");

                    gpio_set_level(BUZZER,1);

                    for(int i=0;i<3;i++){

                        gpio_set_level(LED_RED,0);
                        vTaskDelay(pdMS_TO_TICKS(200));

                        gpio_set_level(LED_RED,1);
                        vTaskDelay(pdMS_TO_TICKS(200));
                    }

                    vTaskDelay(pdMS_TO_TICKS(1400));

                    gpio_set_level(BUZZER,0);

                    estado_bloqueado();
                }

                vTaskDelay(pdMS_TO_TICKS(1500));
            }
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
