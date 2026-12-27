#pragma once
#include "esp_timer.h"
#include <cstdio>
#include <cstdlib>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
// 仅台架编译。各轮缓冲由 Core 1 填写，停激励后由 Core 0 整段发出。
#include "hw/dob.h"
#include <cstdint>
#include "esp_rom_serial_output.h"
#include "esp_rom_crc.h"
#include "esp_app_desc.h"

namespace low
{
    struct Window
    {
        uint32_t us;
        uint16_t seq, angle, a, b, plan, start, mid, end;
    };
    inline unsigned scan[2], scan_count = 0;
    inline float magnitude;
    inline bool raw_scan = false, old_window = false, force_b = false;
    // 开关运行时只统计原始码直方图，叠加记录大偏差事件，不修改任何采样。
    struct Event
    {
        uint32_t us;
        uint16_t a, b, bus, phase, da, db;
        int16_t iq, id, dist, comp;
    };
    struct Hist
    {
        uint16_t codes[2][2][4096];
        unsigned total[2];
        Event events[2][256];
    };
    bool offline(const char *line);
    // 车体坐标。角度保留传感器原码，解包后再乘输出的方向。电流 mA、电压 mV。
    struct Frame
    {
        uint32_t us, seq;
        uint16_t raw, age, a, b, bus, phase, duty_a, duty_b;
        int16_t req, dist, comp, ref, iq, id, vd, vq;
        float speed;
    };
    // 长时间单圈按固定抽取间隔存储编码器采样时刻相对网格的偏差。
    struct Tiny
    {
        int16_t offset;
        uint16_t raw;
        int16_t iq;
        int8_t req, comp;
    };
    struct Side
    {
        uint32_t adopted, computed, written, latched, r10, r90;
        float actual;
    };
    struct Path
    {
        uint32_t seq, imu, encoder[2], estimate, state, read, begin, end, issued;
        float target[2];
        Side side[2];
    };
    struct Encoder
    {
        uint32_t us;
        uint16_t raw, age;
        float input, speed, dist;
    };
    struct Record
    {
        unsigned n = 0, seen = 0;
        float dist = 0, comp = 0, ref = 0, vd = 0, vq = 0;
        uint32_t seq = 0, last_iq = 0;
    };
    inline Record rec[2];
    inline TaskHandle_t subscriber = nullptr; // 仅实验的 IMU 同步对照
    inline unsigned continuous = 0, setting = 0;
    inline dob::Parameters next{};
    inline unsigned kind, stride, active = 0, capacity, origin;
    inline uint8_t *memory = nullptr;
    inline unsigned encoder_side, base_seq, commands;
    inline Path *path(unsigned seq)
    {
        const unsigned pos = seq - base_seq - 1;
        return pos < capacity ? reinterpret_cast<Path *>(memory) + pos : nullptr;
    }
    inline void accept(unsigned i, unsigned seq, float req)
    {
        if(active != 3)
            return;
        auto *p = path(seq);
        if(p && !p->side[i].adopted)
        {
            p->side[i].adopted = esp_timer_get_time();
            p->side[i].actual = (i ? 1.f : -1.f) * req;
        }
    }
    inline void latch(unsigned i, unsigned seq, uint32_t us)
    {
        auto *p = path(seq);
        if(p && !p->side[i].latched)
            p->side[i].latched = us;
    }
    inline int direction[2];
    inline bool take(unsigned i)
    {
        auto &r = rec[i];
        return r.seen++ % stride == 0 && r.n < capacity;
    }
    inline void encoder(unsigned i, uint32_t us, unsigned raw, float input, float vel, float dist)
    {
        if(active != 2 || i != encoder_side || !take(i))
            return;
        auto &r = rec[i];
        reinterpret_cast<Encoder *>(memory)[r.n++] = {us - origin, uint16_t(raw), uint16_t(us - r.last_iq),
                                                      input,       vel,           dist};
    }
    inline void response(unsigned i, unsigned us, float iq)
    {
        auto &r = rec[i];
        auto *p = path(r.seq);
        if(!p)
            return;
        auto &w = p->side[i];
        if(!w.computed)
            w.computed = esp_timer_get_time();
        if(w.latched && int32_t(us - w.latched) >= 0)
        {
            const float prev = r.seq == base_seq + 1 ? 0.f : (p - 1)->target[i];
            const float change = w.actual - prev;
            const float delta = iq * (i ? 1.f : -1.f) - prev;
            if(!w.r10 && delta * change >= .1f * change * change)
                w.r10 = us;
            if(!w.r90 && delta * change >= .9f * change * change)
                w.r90 = us;
        }
    }

    template <class S, class E, class C>
    inline void sample(unsigned i, const S &s, const E &e, const C &c, float request, float vd, float vq)
    {
        auto &r = rec[i];
        if(active == 7)
        {
            Hist &h = *reinterpret_cast<Hist *>(memory);
            ++h.codes[i][0][s.raw_a];
            ++h.codes[i][1][s.raw_b];
            const int offset = i ? 1880 : 1892;
            ++r.seen;
            if((abs(int(s.raw_a) - offset) >= 50 || abs(int(s.raw_b) - offset) >= 50) && h.total[i]++ < 256)
            {
                auto &row = h.events[i][r.n++];
                row = {s.timestamp_us - origin, uint16_t(s.raw_a),      uint16_t(s.raw_b),
                       uint16_t(s.raw_bus),     uint16_t(s.a_start),    uint16_t(s.duty_a),
                       uint16_t(s.duty_b),      int16_t(c.iq_A * 1000), int16_t(c.id_A * 1000),
                       int16_t(r.dist * 1000),  int16_t(r.comp * 1000)};
            }
            return;
        }
        if((active != 1 && active != 4) || !take(i))
            return;
        const float sign = i ? 1.f : -1.f;
        if(active == 4)
        {
            auto &dst = reinterpret_cast<Tiny *>(memory)[i * capacity + r.n];
            dst = {int16_t(e.timestamp_us - origin - r.n * stride * 100),
                   uint16_t(e.single_turn_rad * 651.8986469f + .5f), int16_t(sign * c.iq_A * 1000),
                   int8_t(sign * request * 125), int8_t(sign * r.comp * 250)};
            ++r.n;
            return;
        }
        auto &row = reinterpret_cast<Frame *>(memory)[i * capacity + r.n++];
        row = {s.timestamp_us - origin,
               r.seq,
               uint16_t(e.single_turn_rad * 651.8986469f + .5f),
               uint16_t(s.timestamp_us - e.timestamp_us),
               uint16_t(s.raw_a),
               uint16_t(s.raw_b),
               uint16_t(s.raw_bus),
               uint16_t(s.a_start),
               uint16_t(s.duty_a),
               uint16_t(s.duty_b),
               int16_t(sign * request * 1000),
               int16_t(sign * r.dist * 1000),
               int16_t(sign * r.comp * 1000),
               int16_t(sign * r.ref * 1000),
               int16_t(sign * c.iq_A * 1000),
               int16_t(c.id_A * 1000),
               int16_t(vd * 1000),
               int16_t(sign * vq * 1000),
               sign * c.encoder_direction * e.speed_rad_s};
    }
    inline void dump(const void *ptr, unsigned length)
    {
        const auto *p = static_cast<const uint8_t *>(ptr);
        printf("BLOB %u %08lx\n", length, (unsigned long)esp_rom_crc32_le(0, p, length));
        for(unsigned i = 0; i < length; ++i)
        {
            esp_rom_output_tx_one_char(p[i]);
            if((i & 255) == 255)
                vTaskDelay(1);
        }
    }
    inline bool prepare(unsigned ms, unsigned every, unsigned type, unsigned side)
    {
        if(!every)
            return true;
        stride = every;
        kind = type;
        encoder_side = side;
        capacity = type == 2 ? 5800 : (ms * 10 + 100) / every + 8;
        if(type == 3)
            capacity = ms * 1000 / (1000000 / side) + 2;
        unsigned size = type == 2   ? capacity * sizeof(Encoder)
                        : type == 3 ? capacity * sizeof(Path)
                                    : capacity * 2 * (type == 4 ? sizeof(Tiny) : sizeof(Frame));
        if(type == 7)
            capacity = size = sizeof(Hist);
        commands = 0;
        memory = static_cast<uint8_t *>(calloc(1, size));
        if(!memory)
            return false;
        for(auto &r : rec)
            r.seen = r.n = 0;
        origin = esp_timer_get_time();
        __atomic_store_n(&active, type, __ATOMIC_RELEASE);
        return true;
    }
    inline void finish()
    {
        if(!memory)
            return;
        __atomic_store_n(&active, 0U, __ATOMIC_RELEASE);
        vTaskDelay(2);
    }
    inline void fetch()
    {
        printf("CAP %u %u %u %u %u %u %u %d %d\n", origin, kind, stride, rec[0].seen, rec[1].seen, rec[0].n,
               rec[1].n, direction[0], direction[1]);
        if(kind >= 5)
            dump(memory, capacity);
        else if(kind == 3)
            dump(memory, commands * sizeof(Path));
        else if(kind == 4)
            for(unsigned i = 0; i < 2; ++i)
                dump(memory + i * capacity * sizeof(Tiny), rec[i].n * sizeof(Tiny));
        else if(kind == 2)
            dump(memory, rec[encoder_side].n * sizeof(Encoder));
        else
            for(unsigned i = 0; i < 2; ++i)
                dump(memory + i * capacity * sizeof(Frame), rec[i].n * sizeof(Frame));
        puts("FETCHED");
    }
} // namespace low
