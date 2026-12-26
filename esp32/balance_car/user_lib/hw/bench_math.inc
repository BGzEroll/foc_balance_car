// PWM 尚未启动，按相同的相位序列对照完整表、四分之一表、Q15 表和 libm。
template <unsigned N, unsigned method> static void compare_math()
{
    using element = std::conditional_t<method == 2, int16_t, float>;
    constexpr unsigned size = method == 1 ? N / 4 + 1 : N;
    auto table = static_cast<element *>(malloc(size * sizeof(element)));
    for(unsigned i = 0; i < size; ++i)
    {
        float y = sinf(TWO_PI * i / N);
        table[i] = method == 2 ? roundf(y * 32767) : y;
    }
    auto at = [&](unsigned i)
    {
        i &= N - 1;
        if constexpr(method == 1)
        {
            unsigned j = i % (N / 2);
            float v = table[j > N / 4 ? N / 2 - j : j];
            return i >= N / 2 ? -v : v;
        }
        if constexpr(method == 2)
            return float(table[i]) * (1.f / 32767.f);
        return float(table[i]);
    };
    unsigned sum = 0, best = ~0u, worst = 0;
    float error = 0, vector = 0;
    for(unsigned i = 0; i < 16384; ++i)
    {
        float x = (i * 7919 % 16384) * (TWO_PI / 16384);
        float sn, cs;
        auto begin = esp_cpu_get_cycle_count();
        asm volatile("" : "+f"(x)::"memory");
        if constexpr(method == 3)
        {
            sn = sinf(x);
            cs = cosf(x);
        }
        else
        {
            float u = x * (N / TWO_PI);
            unsigned p = unsigned(u);
            float f = u - p;
            auto interpolate = [&](unsigned j) { return at(j) + f * (at(j + 1) - at(j)); };
            sn = interpolate(p);
            cs = interpolate(p + N / 4);
        }
        asm volatile("" ::"f"(sn), "f"(cs) : "memory");
        unsigned dt = esp_cpu_get_cycle_count() - begin;
        sum += dt;
        if(dt < best)
            best = dt;
        if(dt > worst)
            worst = dt;
        auto ref_s = sinf(x), ref_c = cosf(x);
        vector = fmaxf(vector, fmaxf(fabsf(ref_s - sn), fabsf(ref_c - cs)));
        error = fmaxf(error, fabsf(atan2f(sn * ref_c - cs * ref_s, cs * ref_c + sn * ref_s)));
    }
    printf("MATH %u %u %u %.3f %u %u %.7g %.7g\n", method, N,
           method == 3 ? 0u : unsigned(size * sizeof(element)), sum / 16384.f, best, worst, error, vector);
    free(table);
}
