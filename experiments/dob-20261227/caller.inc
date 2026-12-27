// 仅在独立导出树内插入 DIRECT_IQ 的串口调用点。原 servo 和电机目标路径不变。
if(!strcmp(line,"NATIVE LOSS"))
{
    if(!servo::publish(.08f,-.08f)) { puts("REJECTED");return; }
    vTaskDelay(40);
    motor::foc_info actual{};
    motor::get_info(actual);
    printf("LOSS %u %lld %d\n",unsigned(actual.fault.code),
        static_cast<long long>(actual.fault.timestamp_us-actual.command_us),motor::outputs_forced_low());
    return;
}
unsigned hz, frequency;
float left,right;
if(sscanf(line,"NATIVE %u %f %f %u",&hz,&left,&right,&frequency)==4 &&
   (hz==100 || hz==200 || hz==250 || hz==500))
{
    auto wake=xTaskGetTickCount();
    auto begin=esp_timer_get_time();
    unsigned seq=m.command_sequence, good=0, max_age=0, max_period=0;
    uint64_t last=0;
    float cross[2]{},energy[2]{},error[2]{},peak[2]{};
    servo::State snapshot{};
    motor::foc_info actual{};
    for(unsigned i=0;i<2*hz;++i)
    {
        const float wave=sinf(6.28318530718f*frequency*i/hz);
        const float cmd[2]={left*wave,right*wave};
        if(!servo::read(snapshot) || !servo::publish(cmd[0],cmd[1]))break;
        unsigned age=esp_timer_get_time()-snapshot.imu_us;
        if(age>max_age)max_age=age;
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(1000/hz));
        motor::get_info(actual);
        if(actual.command_sequence!=++seq || actual.target[0].iq_A!=-cmd[0] ||
           actual.target[1].iq_A!=cmd[1] || !actual.ready || actual.command_us<=last)break;
        if(last && actual.command_us-last>max_period)max_period=actual.command_us-last;
        last=actual.command_us;
        for(unsigned j=0;j<2;++j)
        {
            const float y=(j?1.f:-1.f)*actual.current[j].iq_A;
            cross[j]+=cmd[j]*y;
            energy[j]+=cmd[j]*cmd[j];
            error[j]+=(y-cmd[j])*(y-cmd[j]);
            peak[j]=fmaxf(peak[j],fabsf(y));
        }
        ++good;
    }
    servo::stop();
    const unsigned elapsed=esp_timer_get_time()-begin;
    vTaskDelay(35);
    motor::get_info(actual);
    printf("NATIVE %u %.3f %.3f %u %u %u %u %u %lu %d %u\n",hz,left,right,frequency,good,elapsed,
        max_age,max_period,(unsigned long)actual.command_sequence,actual.ready,unsigned(actual.fault.code));
    for(unsigned i=0;i<2;++i)
        printf("NATIVE_WHEEL %u %.5f %.5f %.5f %.5f %.5f\n",i,energy[i]?cross[i]/energy[i]:0.f,
            good?sqrtf(error[i]/good):0.f,peak[i],actual.target[i].iq_A,actual.current[i].iq_A);
    puts("END native");
    return;
}
