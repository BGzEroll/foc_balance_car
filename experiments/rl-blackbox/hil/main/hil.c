#include <stdint.h>
#include <string.h>
#include <math.h>
#include "driver/uart.h"
#include "esp_private/esp_clk.h"
#include "esp_timer.h"
#include "actor_params.h"

#define port UART_NUM_0
#define INPUT_MAGIC 0x42524c31u
#define OUTPUT_MAGIC 0x42524f31u
#define BASE 16
#define HISTORY_SLOTS 16

typedef struct {
    uint32_t magic, sequence, opcode, stride;
    float input[BASE];
    uint32_t crc;
} packet;

typedef struct {
    uint32_t magic, sequence, cycles, mhz, tag, stride, error;
    float output[2];
    uint32_t crc;
} reply;

static float history[HISTORY_SLOTS][BASE];
static uint32_t age;
static float x[ACTOR_INPUTS];
static float a[ACTOR_WIDTH], b[ACTOR_WIDTH];

static uint32_t crc32(const void *data,int length)
{
    const uint8_t *src = data;
    uint32_t crc = 0xffffffffu;
    while (length--) {
        crc ^= *src++;
        for (int i=0;i<8;++i)
            crc = (crc>>1) ^ (0xedb88320u & -(crc&1u));
    }
    return ~crc;
}

static inline uint32_t cycles(void)
{
    uint32_t value;
    __asm__ volatile("rsr.ccount %0":"=a"(value)::"memory");
    return value;
}

static void dense(const float *in,float *out,const float *w,const float *bias,int cols,int rows,
                  int relu,int optimize)
{
    for (int i=0;i<rows;++i) {
        float s=bias[i];
        if (optimize) {
            float s1=0,s2=0,s3=0;
            for (int j=0;j<cols;j+=4) {
                s+=w[j]*in[j];
                s1+=w[j+1]*in[j+1];
                s2+=w[j+2]*in[j+2];
                s3+=w[j+3]*in[j+3];
            }
            s=(s+s1)+(s2+s3);
        } else {
            for (int j=0;j<cols;++j) s+=w[j]*in[j];
        }
        out[i]=relu ? fmaxf(s,0) : tanhf(s);
        w+=cols;
    }
}

static void infer(reply *out,const packet *in)
{
    uint32_t slot=age&(HISTORY_SLOTS-1);
    memcpy(history[slot],in->input,sizeof(in->input));
    for (int i=0;i<=ACTOR_HISTORY;++i) {
        unsigned offset=i*in->stride;
        if (age>=offset)
            memcpy(&x[i*BASE],history[(slot-offset)&(HISTORY_SLOTS-1)],sizeof(in->input));
        else
            memset(&x[i*BASE],0,sizeof(in->input));
    }
    ++age;
    const int optimized=in->opcode==2;
    const uint32_t start=cycles();
    dense(x,a,w0,b0,ACTOR_INPUTS,ACTOR_WIDTH,1,optimized);
    dense(a,b,w1,b1,ACTOR_WIDTH,ACTOR_WIDTH,1,optimized);
    dense(b,out->output,w2,b2,ACTOR_WIDTH,2,0,optimized);
    out->cycles=cycles()-start;
}

static int read_packet(packet *p)
{
    uint32_t seen=0;
    uint8_t byte;
    while (1) {
        if (uart_read_bytes(port,&byte,1,pdMS_TO_TICKS(60))!=1) return 0;
        seen=(seen>>8)|((uint32_t)byte<<24);
        if (seen==INPUT_MAGIC) break;
    }
    p->magic=seen;
    int offset=4;
    while(offset<sizeof(*p)) {
        int n=uart_read_bytes(port,(uint8_t*)p+offset,sizeof(*p)-offset,pdMS_TO_TICKS(60));
        if(n<=0)return 0;
        offset+=n;
    }
    return 1;
}

void app_main(void)
{
    uart_config_t config = {.baud_rate=460800, .data_bits=UART_DATA_8_BITS,
        .parity=UART_PARITY_DISABLE,.stop_bits=UART_STOP_BITS_1,.flow_ctrl=UART_HW_FLOWCTRL_DISABLE,
        .source_clk=UART_SCLK_DEFAULT};
    uart_driver_install(port,1024,0,0,NULL,0);
    uart_param_config(port,&config);
    uart_set_pin(port,43,44,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE);
    reply previous={};
    for (;;) {
        packet in;
        if (!read_packet(&in))continue;
        if (crc32(&in,sizeof(in)-4)!=in.crc)continue;
        if (previous.magic && previous.sequence==in.sequence && in.opcode!=0) {
            uart_write_bytes(port,&previous,sizeof(previous));
            continue;
        }
        reply out={.magic=OUTPUT_MAGIC,.sequence=in.sequence,.tag=ACTOR_TAG,
                   .mhz=esp_clk_cpu_freq()/1000000u,.stride=in.stride};
        if (in.opcode==0) {
            age=0;
        } else if ((in.opcode==1 || in.opcode==2) && in.stride>0 &&
                   ACTOR_HISTORY * in.stride<HISTORY_SLOTS) {
            infer(&out,&in);
        } else out.error=1;
        out.crc=crc32(&out,sizeof(out)-4);
        previous=out;
        uart_write_bytes(port,&out,sizeof(out));
    }
}
