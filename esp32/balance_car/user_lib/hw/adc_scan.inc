// 仅在 PWM 强制低、ADC 校准完成后运行。分别比较母线跳变后首读和重复读。
void scan()
{
    const auto amp = SENS.sar_amp_ctrl1.val;
    const auto amp2 = SENS.sar_amp_ctrl2.val;
    const auto cycle = REGI2C_READ_MASK(I2C_SAR_ADC, ADC_SAR1_SAMPLE_CYCLE_ADDR);
    printf("SAR div=%u amp=%lx/%lx cycle=%u power=%u\n",unsigned(SENS.sar_reader1_ctrl.sar1_clk_div),
           amp,amp2,unsigned(cycle),unsigned(SENS.sar_power_xpd_sar.force_xpd_sar));
    struct Test { unsigned div, wait, sample; };
    const Test tests[]={{1,0,cycle},{0,1,1},{0,1,2},{0,1,3},{0,1,4},{0,1,5},{0,1,6},{0,1,7},{1,1,3},{1,1,5},{1,1,7},{1,0,cycle}};
    for(auto t:tests) {
        adc_ll_set_sar_clk_div(ADC_UNIT_1,t.div);
        SENS.sar_amp_ctrl1.val=t.wait?0x10001:amp;
        SENS.sar_amp_ctrl2.sar_amp_wait3=t.wait?1:amp2>>16;
        adc_ll_set_sample_cycle(t.sample);
        for(unsigned ch=0;ch<5;++ch) {
            unsigned sum=0,lo=4096,hi=0,n=0,total=0,min_cycles=~0u;
            int diff=0;
            uint64_t square=0;
            for(unsigned i=0;i<512;++i) {
                uint16_t a,b,prev;
                if(!read(CHANNEL[ch==4?0:4],prev))break;
                auto start=esp_cpu_get_cycle_count();
                if(!read(CHANNEL[ch],a))break;
                unsigned dt=esp_cpu_get_cycle_count()-start;
                if(!read(CHANNEL[ch],b))break;
                total+=dt; if(dt<min_cycles)min_cycles=dt;
                sum+=a;square+=a*a;diff+=a-b;
                if(a<lo)lo=a;
                if(a>hi)hi=a;
                ++n;
            }
            printf("ADC %u %u %u %u %u %u %u %u %llu %u %u %d\n",t.div,t.wait,t.sample,ch,n,total,min_cycles,sum,square,lo,hi,diff);
            if(!n)break;
        }
    }
}
