#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sensor.h"
#include "balance.h"
#include "actor_params.h"

static_assert(ACTOR_HISTORY==0);
static void emit(const char *message)
{
    uart_write_bytes(UART_NUM_0,message,strlen(message));
}
static void dense(const float* x,const float* w,const float* bias,float* y,
                  int columns,int rows,bool relu)
{
    for (int j=0;j<rows;++j) {
        float sum=bias[j];
        for (int i=0;i<columns;++i) sum+=w[i]*x[i];
        y[j]=relu?fmaxf(sum,0):tanhf(sum);
        w+=columns;
    }
}
// Read-only presence check on the two buses documented by the installed board.
static bool probe(int port,gpio_num_t sda,gpio_num_t scl,int second_addr)
{
    i2c_master_bus_config_t config{};
    config.i2c_port=port;
    config.sda_io_num=sda;
    config.scl_io_num=scl;
    config.clk_source=I2C_CLK_SRC_DEFAULT;
    config.glitch_ignore_cnt=7;
    config.flags.enable_internal_pullup=1;
    i2c_master_bus_handle_t bus=nullptr;
    const auto created=i2c_new_master_bus(&config,&bus);
    if(created!=ESP_OK) {
        char line[96];
        snprintf(line,sizeof(line),"SHADOW I2C bus %d: %s\n",port,esp_err_to_name(created));
        emit(line);
        return false;
    }
    const auto encoder=i2c_master_probe(bus,0x36,30);
    const auto second=second_addr ? i2c_master_probe(bus,second_addr,30) : ESP_OK;
    char line[136];
    snprintf(line,sizeof(line),"SHADOW I2C bus %d 0x36 %s aux 0x%02x %s\n",port,
        esp_err_to_name(encoder),second_addr,esp_err_to_name(second));
    emit(line);
    i2c_del_master_bus(bus);
    return encoder==ESP_OK && second==ESP_OK;
}

extern "C" void app_main()
{
    uart_config_t c{};
    c.baud_rate=460800;
    c.data_bits=UART_DATA_8_BITS;
    c.parity=UART_PARITY_DISABLE;
    c.stop_bits=UART_STOP_BITS_1;
    c.flow_ctrl=UART_HW_FLOWCTRL_DISABLE;
    c.source_clk=UART_SCLK_DEFAULT;
    uart_driver_install(UART_NUM_0,512,0,0,nullptr,0);
    uart_param_config(UART_NUM_0,&c);
    uart_set_pin(UART_NUM_0,43,44,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE);
    emit("SHADOW_BEGIN no motor component\n");
    const bool left=probe(0,GPIO_NUM_37,GPIO_NUM_36,0);
    const bool right=probe(1,GPIO_NUM_8,GPIO_NUM_9,0x68);
    if(!left || !right) {emit("SHADOW_END sensors unavailable\n");return;}
    if(!sensor::init()) {
        emit("SHADOW sensor init failed\n");
        return;
    }
    const int64_t end=esp_timer_get_time()+9000000;
    uint64_t previous_stamp=0, valid=0;
    float goal=0,heading=0,previous[2]{};
    while(esp_timer_get_time()<end) {
        uint32_t events=0;
        xTaskNotifyWait(0,UINT32_MAX,&events,pdMS_TO_TICKS(5));
        sensor::poll(events);
        sensor::package p{};
        if(!sensor::get_package(p) || p.imu.timestamp_us==previous_stamp)continue;
        const auto begin=esp_timer_get_time();
        const float angle[]={-p.left_encoder.angle_rad,p.right_encoder.angle_rad};
        if(!sensor::update_attitude(p,angle,false,true))continue;
        const float wheel[]={-p.left_encoder.speed_rad_s,p.right_encoder.speed_rad_s};
        const auto m=balance::observe(p.imu.angle,p.imu.gyro,wheel);
        const float pos=.0325f*(.5f*(angle[0]+angle[1])+m.pitch_rad);
        if(!valid){goal=pos;heading=m.yaw_rad;}
        const float yaw=heading-m.yaw_rad;
        // No drive is enabled. Iq feedback is zero and the input bus voltage is
        // the idle voltage from the supervised serial STATUS sample.
        float x[16]={(goal-pos)/.12f,m.speed_m_s/.30f,m.pitch_rad/.16f,m.pitch_rate_rad_s/2,
            atan2f(sinf(yaw),cosf(yaw))/.65f,m.yaw_rate_rad_s/1.6f,p.imu.angle[1]/.20f,p.imu.gyro[1]/2,
            (wheel[1]-wheel[0])*.0325f/1.5f,0,0,0,0,(8.15f-7.5f)/1.5f,previous[0],previous[1]};
        for(float &v:x)v=std::clamp(v,-6.f,6.f);
        const auto infer_start=esp_timer_get_time();
        float a[ACTOR_WIDTH],b[ACTOR_WIDTH];
        dense(x,w0,b0,a,16,ACTOR_WIDTH,true);
        dense(a,w1,b1,b,ACTOR_WIDTH,ACTOR_WIDTH,true);
        dense(b,w2,b2,previous,ACTOR_WIDTH,2,false);
        const auto done=esp_timer_get_time();
        char line[200];
        snprintf(line,sizeof(line),"SHADOW %llu %u %lld %lld %.6f %.6f %.6f %.6f %.6f %.6f\n",
            (unsigned long long)p.imu.timestamp_us,
            previous_stamp?unsigned(p.imu.timestamp_us-previous_stamp):0u,
            done-infer_start,done-begin,m.pitch_rad,m.pitch_rate_rad_s,
            m.speed_m_s,m.yaw_rate_rad_s,previous[0]*4,previous[1]*4);
        emit(line);
        previous_stamp=p.imu.timestamp_us;
        ++valid;
    }
    emit("SHADOW_END\n");
}
