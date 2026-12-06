// Temporary startup experiment, before sensor readiness/motor alignment.
// Fixed-rate reads deliberately bypass FIFO_COUNT. Never used by the runtime control loop.
{
    vTaskDelay(pdMS_TO_TICKS(100));
    i2c::write_right_sync(0x6a,0xc4);
    uint8_t count[2], packet[22];
    uint16_t available=0;
    while(available<22) {
        ESP_ERROR_CHECK(i2c_master_transmit_receive(i2c::right.dev,&REG_COUNT,1,count,2,20));
        available=(uint16_t(count[0])<<8)|count[1];
        if(available<22) vTaskDelay(1);
    }
    ESP_ERROR_CHECK(i2c_master_transmit_receive(i2c::right.dev,&REG_FIFO,1,packet,22,20));
    const uint64_t began=sys_time::get_us_tick();
    uint64_t deadline=began+7000; // Start with about 2 ms phase margin.
    unsigned bad=0, first_bad=0, max_lateness=0;
    for(unsigned n=0;n<6000;++n,deadline+=5000) {
        while(sys_time::get_us_tick()+1100<deadline) vTaskDelay(1);
        while(sys_time::get_us_tick()<deadline) {}
        unsigned lateness=sys_time::get_us_tick()-deadline;
        max_lateness=std::max(max_lateness,lateness);
        ESP_ERROR_CHECK(i2c_master_transmit_receive(i2c::right.dev,&REG_FIFO,1,packet,22,20));
        float q[4],norm;
        if(!dmp::decode(packet,q,norm)) {
            if(!bad)first_bad=n;
            if(bad<3)printf("DIRECT_FIFO_BAD frame=%u norm=%.6f lateness_us=%u\n",n,norm,lateness);
            ++bad;
        }
    }
    ESP_ERROR_CHECK(i2c_master_transmit_receive(i2c::right.dev,&REG_COUNT,1,count,2,20));
    printf("DIRECT_FIFO_END samples=6000 bad=%u first_bad=%u first_bad_ms=%u max_lateness_us=%u remaining=%u duration_us=%llu\n",
        bad,first_bad,first_bad*5,max_lateness,(unsigned(count[0])<<8)|count[1],
        (unsigned long long)(sys_time::get_us_tick()-began));
    i2c::write_right_sync(0x6a,0xc4);
}
