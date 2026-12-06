#include "controller/balance.h"
#include "hw/motor.h"
#include "hw/gamepad.h"
#include "hw/sensor.h"
#include <cstdio>
#include <cstring>
#include <cmath>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace console {
namespace {
void receive(const char *line) {
    balance::status b{};
    motor::foc_info m{};
    balance::get_status(b);
    motor::get_info(m);
    if(!strcmp(line,"STOP")) {balance::stop();puts("STOPPED");}
    else if(!strcmp(line,"ABORT")) {motor::emergency_stop();balance::stop();puts("ABORTED");}
    else if(!strcmp(line,"START") || !strcmp(line,"LIFT")) {
        puts(!b.active && !b.recovering && balance::start(line[0]=='L') ? "ARMING" : "REJECTED");
    } else if(!strcmp(line,"STATUS")) {
        printf("STATUS %d %d %u %.3f %.5f %.5f %.5f %lu\n",m.ready,b.active,unsigned(m.fault.code),
               m.bus_voltage_V,b.measured.pitch_rad,b.measured.speed_m_s,b.measured.yaw_rad,(unsigned long)b.dt_us);
    } else if(!strcmp(line,"IMU")) {
        sensor::package p{};sensor::get_package(p);
        printf("IMU %llu %lu %lu %lu %lu\n",(unsigned long long)p.imu.timestamp_us,
            (unsigned long)p.imu.sequence,(unsigned long)p.imu.fifo_resets,
            (unsigned long)p.imu.bad_packets,(unsigned long)p.imu.dropped_packets);
    } else if(!strcmp(line,"PAD")) {
        gamepad::state p{};gamepad::get_state(p);
        printf("PAD connected=%d forward=%.3f turn=%.3f buttons=%02x\n",
               p.connected,p.forward,p.turn,unsigned(p.buttons));
    } else if(!strncmp(line,"POSE ",5) && b.active) {
        float distance,yaw;
        if(sscanf(line+5,"%f %f",&distance,&yaw)==2 && std::fabs(distance)<=.25f && std::fabs(yaw)<=1.6f) {
            balance::reference target{};
            target.position_m=b.controller.distance_m+distance;
            target.yaw_rad=b.measured.yaw_rad+yaw;
            puts(balance::set_reference(target) ? "POSE ACCEPTED" : "REJECTED");
        } else puts("REJECTED");
    } else puts("UNKNOWN");
}
void task(void *) {
    setvbuf(stdout,nullptr,_IONBF,0);
    char line[32];unsigned used=0;
    while(true) {
        char c;
        while(read(STDIN_FILENO,&c,1)==1) {
            if(c=='\n' || c=='\r') {
                line[used]=0;
                if(used)receive(line);
                used=0;
            } else if(used<sizeof(line)-1)line[used++]=c;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
}
void init() {xTaskCreatePinnedToCore(task,"balance_console",3072,nullptr,2,nullptr,0);}
}
