#include <stdio.h>
#include <string.h>
#include <math.h> 

#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/i2c.h"


#define I2C_SLAVE_ADDR 0X68
#define TIMEOUT_MS 1000
#define DELAY_MS 1000

static const char *TAG = "i2c";

//test 1 commit
static esp_err_t mpu6050(void)
{
    i2c_config_t i2c_config = {};

    i2c_config.mode = I2C_MODE_MASTER;
    i2c_config.scl_io_num = GPIO_NUM_6;
    i2c_config.sda_io_num = GPIO_NUM_5;
    i2c_config.scl_pullup_en = true;
    i2c_config.sda_pullup_en =  true;
    i2c_config.master.clk_speed =  400000;
    i2c_config.clk_flags = 0;

    ESP_ERROR_CHECK(i2c_param_config(I2C_NUM_0,&i2c_config));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, ESP_INTR_FLAG_LEVEL1));
    return ESP_OK;
}

esp_err_t mpuWriteReg (uint8_t Reg, uint8_t data)
{
    uint8_t writeBuff[2];
    writeBuff[0] = Reg;
    writeBuff[1] = data;
    return i2c_master_write_to_device(I2C_NUM_0, I2C_SLAVE_ADDR, writeBuff, 2, 1000) ;
}

void app_main(void)
{   
    uint8_t read_d[15];
    uint8_t comant = 0x3B;

    ESP_ERROR_CHECK(mpu6050());

    gpio_set_direction(GPIO_NUM_20,GPIO_MODE_OUTPUT);

    mpuWriteReg(0x6B, 0);
    mpuWriteReg(0x19, 7); // frecuencia a 1k Hz
    mpuWriteReg(0x1B, 0);

    // datos para filtro kalman

    float EulerSaved[3][3] = {
        {0, 0, 0},
        {0, 0, 0},
        {0, 0, 0}
    };

    float dt = 0.1;    // seconds of time-step
    float dt2= dt/2;
    float g = 9.8;
    
    float phi = 0 ;
    float w1 = 0;
    float w2 = 0;
    float w3 = 0;
    float f1 = 0;
    float f2 = 0;
    float f3 = 0;
    float pi = 3.141;
    float ppp = 1;
    float P[4] = {  0, 0, 
                    0, 0};
    float Q[2] = {0, 0};
    float R[3] = {0, 0, 0};
    float psi = 0.0 ;     // rad
    float theta = 0.0 ;

    int16_t acc_mpu[3] = {0, 0, 0};
    float acc[3] = {0, 0, 0};
    float prev_acc[3] = {0, 0, 0};
    float iir_acc[3] = {0, 0, 0};
    float lpf_acc_alpha = 0.35;

    int16_t gyr_mpu[3] = {0, 0, 0};
    float gyr[3] = {0, 0, 0};
    float prev_gyr[3] = {0, 0, 0};
    float iir_gyr[3] = {0, 0, 0};
    float lpf_gyr_alpha = 0.25;

    while (1)
    {   //--------------------------------------- Leer datos del sensor ----------------------------------------
        i2c_master_write_read_device(I2C_NUM_0, I2C_SLAVE_ADDR, &comant, 1, read_d, 15, pdMS_TO_TICKS(1000));

        //ESP_LOG_BUFFER_HEX(TAG, read_d, 15);
        //---------Aceleracion---------------
        acc_mpu[0] = (read_d[0]<<8)|read_d[1];
        acc_mpu[1] = (read_d[2]<<8)|read_d[3];
        acc_mpu[2] = (read_d[4]<<8)|read_d[5];
        
        acc[1] = -(float)acc_mpu[0]/16384.0;   // X-> Y
        acc[0] = -(float)acc_mpu[1]/16384.0;   // Y-> X
        acc[2] = -(float)acc_mpu[2]/16384.0;  // Z-> -Z  [G] normalizado 

        acc[0]  = acc[0] *g;  
        acc[1]  = acc[1] *g;  //[m/s^2]
        acc[2]  = acc[2] *g;

        //ESP_LOGI(TAG,"\nax=%.2f\tay=%.2f\taz=%.2f",aX ,aY, aZ);
        //-------------Temperatura---------------
        int16_t temp = (read_d[6]<<8)|read_d[7];
        float Temperature_C = (float)temp/340.0 + 36.53;
        //ESP_LOGI(TAG,"\n temp:%.2f", Temperature_C );
        //-------------Velocidad angular-------------
        gyr_mpu[0] = (read_d[8]<<8)|read_d[9];
        gyr_mpu[1] = (read_d[10]<<8)|read_d[11];
        gyr_mpu[2] = (read_d[12]<<8)|read_d[13];

        gyr[1] = -(float)gyr_mpu[0]/131.0;
        gyr[0] = -(float)gyr_mpu[1]/131.0;
        gyr[2] = -(float)gyr_mpu[2]/131.0;  //[°/s]

        gyr[0] = gyr[0]*pi/180.0;
        gyr[1] = gyr[1]*pi/180.0;
        gyr[2] = gyr[2]*pi/180.0;     //rad/s

        //printf("{[%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]}\n", acc[0], acc[1], acc[2], gyr[0], gyr[1], gyr[2], Temperature_C);
        
        //printf("%.3f, ",gyr[2]);
        //------------------------------Filtro IIR -----------------------------------------
        acc[0] = lpf_acc_alpha*prev_acc[0] + (1-lpf_acc_alpha)*acc[0];
        acc[1] = lpf_acc_alpha*prev_acc[1] + (1-lpf_acc_alpha)*acc[1];
        acc[2] = lpf_acc_alpha*prev_acc[2] + (1-lpf_acc_alpha)*acc[2];

        gyr[0] = lpf_gyr_alpha*prev_gyr[0] + (1-lpf_gyr_alpha)*gyr[0];
        gyr[1] = lpf_gyr_alpha*prev_gyr[1] + (1-lpf_gyr_alpha)*gyr[1];
        gyr[2] = lpf_gyr_alpha*prev_gyr[2] + (1-lpf_gyr_alpha)*gyr[2];

        prev_acc[0] = acc[0];
        prev_acc[1] = acc[1];
        prev_acc[2] = acc[2];

        prev_gyr[0] = gyr[0];
        prev_gyr[1] = gyr[1];
        prev_gyr[2] = gyr[2];

        //printf("%.3f \n ",gyr[2]);
        
        
        //phi * pi/180;

        //ESP_LOGI(TAG,"\ngx=%.2f\tgy=%.2f\tgz=%.2f",gX ,gY, gZ);

        //----------------------------Filtro kalman-----------------------------

        float p = gyr[0];
        float q = gyr[1];
        float r = gyr[2];

        float sp = sin(phi);
        float cp = cos(phi);
        float tt = tan(theta);


        //----integracion de euler-------
        phi = phi + dt*(p + tt*(q*sp + r*cp));  // rad
        theta = theta + dt*(q*cp - r*sp);

        //float test = 180.0/pi;
        //float test1 = pi/180;
        float phi_deg = phi*180.0/pi;
        float theta_deg = theta*180.0/pi;

        printf("%.3f, %.3f,%.3f, %.3f \n ", phi, theta, phi_deg, theta_deg);


        //ESP_LOGI(TAG,"\nx=%.2f\ty=%.2f\tz=%.2f\tp=%.2f",PsiSaved ,ThetaSaved, PhiSaved,ppp);
        //printf("{\"inertial\": [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]}\n", aX, aY, aZ, gX, gY, gZ);
        //printf("{\"inertial\": [%.3f, %.3f, %.3f, %.3f]}\n", PsiSaved, ThetaSaved, PhiSaved, ppp);  
          
        vTaskDelay(pdMS_TO_TICKS(100));
        /*
        gpio_set_level(GPIO_NUM_20, 1);
        printf("ga\n");
        vTaskDelay(pdMS_TO_TICKS(100));
        gpio_set_level(GPIO_NUM_20, 0);
        vTaskDelay(pdMS_TO_TICKS(600));
        */
    }
    

}
//pruebasdasjfnbkja
