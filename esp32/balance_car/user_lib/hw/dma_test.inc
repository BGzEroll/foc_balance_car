#include "esp_adc/adc_continuous.h"

namespace dma_test {
struct Result {
    unsigned n, first, last, overflows, bad, samples, bins[10], wait, max_wait;
};
static Result result;
static bool IRAM_ATTR done(adc_continuous_handle_t, const adc_continuous_evt_data_t *event, void *)
{
    const auto now=unsigned(esp_timer_get_time());
    mcpwm_timer_status_reg_t status{};
    status.val=MCPWM1.timer[0].timer_status.val;
    const auto phase=status.timer_direction ? 8000-status.timer_value:status.timer_value;
    ++result.bins[(phase%8000)/800];
    if(!result.n++)result.first=now;
    result.last=now;
    auto data=reinterpret_cast<const adc_digi_output_data_t *>(event->conv_frame_buffer);
    for(unsigned i=0;i<event->size/sizeof(*data);++i) {
        if(!result.samples)result.samples=data[i].type2.channel-1;
        if(data[i].type2.channel!=1+(result.samples++%4))++result.bad;
    }
    return false;
}
static bool IRAM_ATTR overflow(adc_continuous_handle_t,const adc_continuous_evt_data_t *,void *)
{
    ++result.overflows;
    return false;
}
// 独立时基，不接输出引脚。ADC1 归还后才能创建 one-shot 句柄。
void run()
{
    mcpwm_timer_handle_t timer;
    mcpwm_timer_config_t cfg{};
    cfg.group_id=1;
    cfg.clk_src=MCPWM_TIMER_CLK_SRC_DEFAULT;
    cfg.resolution_hz=80000000;
    cfg.period_ticks=8000;
    cfg.count_mode=MCPWM_TIMER_COUNT_MODE_UP_DOWN;
    ESP_ERROR_CHECK(mcpwm_new_timer(&cfg,&timer));
    ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer,MCPWM_TIMER_START_NO_STOP));
    for(unsigned test=0;test<6;++test) {
        adc_continuous_handle_t handle;
        adc_continuous_handle_cfg_t init{};
        init.max_store_buf_size=4096;
        init.conv_frame_size=test>=4 ? 16:32;
        ESP_ERROR_CHECK(adc_continuous_new_handle(&init,&handle));
        adc_digi_pattern_config_t channels[4]{};
        for(int i=0;i<4;++i) {
            channels[i].unit=ADC_UNIT_1;
            channels[i].channel=i+1;
            channels[i].atten=ADC_ATTEN_DB_12;
            channels[i].bit_width=12;
        }
        adc_continuous_config_t c{};
        c.adc_pattern=channels;
        c.pattern_num=4;
        c.conv_mode=ADC_CONV_SINGLE_UNIT_1;
        c.sample_freq_hz=test==1?62500:80000;
        ESP_ERROR_CHECK(adc_continuous_config(handle,&c));
        adc_continuous_evt_cbs_t cb{};
        cb.on_conv_done=done;
        cb.on_pool_ovf=overflow;
        ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(handle,&cb,nullptr));
        result={};
        ESP_ERROR_CHECK(adc_continuous_start(handle));
        if(test>=2) {
            // 80 MHz / (16+2/3) / (2*30)
            adc_ll_digi_controller_clk_div(test==2?19:9,1,0);
            adc_ll_digi_set_trigger_interval(test==2?25:50);
        }
        unsigned count=0;
        uint8_t data[32];
        auto start=esp_timer_get_time();
        while(esp_timer_get_time()-start<1200000) {
            uint32_t bytes;
            if(adc_continuous_read(handle,data,init.conv_frame_size,&bytes,10)==ESP_OK) {
                unsigned lag=unsigned(esp_timer_get_time())-result.last;
                result.wait+=lag;
                if(lag>result.max_wait)result.max_wait=lag;
                ++count;
            }
        }
        ESP_ERROR_CHECK(adc_continuous_stop(handle));
        ESP_ERROR_CHECK(adc_continuous_deinit(handle));
        printf("DMA %u %u %u %u %u %u %u %u %u",test,unsigned(init.conv_frame_size),result.n,result.last-result.first,
               result.overflows,result.bad,count,result.wait,result.max_wait);
        for(auto v:result.bins)printf(" %u",v);
        puts("");
    }
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer,MCPWM_TIMER_STOP_EMPTY));
    vTaskDelay(2);
    ESP_ERROR_CHECK(mcpwm_timer_disable(timer));
    ESP_ERROR_CHECK(mcpwm_del_timer(timer));
}
}
