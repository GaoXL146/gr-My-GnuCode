/* -*- c++ -*- */
/*
 * Copyright 2013, 2018 Free Software Foundation, Inc.
 *
 * This file is part of GNU Radio
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 */

// 配置文件包含
#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "ofdm_carrier_allocator_cvc_impl.h"
#include <gnuradio/io_signature.h>

// 命名空间：GNU Radio的digital模块
namespace gr {
namespace digital {

// 工厂方法：创建ofdm_carrier_allocator_cvc的实例（GNU Radio常用模式）
ofdm_carrier_allocator_cvc::sptr ofdm_carrier_allocator_cvc::make(
    int fft_len,                                                // - fft_len：FFT长度（即OFDM符号包含的子载波数量）
    const std::vector<std::vector<int>>& occupied_carriers,     // - occupied_carriers：数据符号占用的子载波索引（二维向量，支持多组模式循环）
    const std::vector<std::vector<int>>& pilot_carriers,        // - pilot_carriers：导频符号占用的子载波索引（二维向量，支持多组模式循环）
    const std::vector<std::vector<gr_complex>>& pilot_symbols,  // - pilot_symbols：导频符号值（与pilot_carriers对应）
    const std::vector<std::vector<gr_complex>>& sync_words,     // - sync_words：同步字（用于帧同步，长度需与FFT长度一致）
    const std::string& len_tag_key,                             // - len_tag_key：长度标签的键（用于标记帧长度）
    const bool output_is_shifted)                               // - output_is_shifted：输出是否移位（是否将负频率移到右侧，对应FFT的频域移位）
{
    return gnuradio::make_block_sptr<ofdm_carrier_allocator_cvc_impl>(fft_len,
                                                                      occupied_carriers,
                                                                      pilot_carriers,
                                                                      pilot_symbols,
                                                                      sync_words,
                                                                      len_tag_key,
                                                                      output_is_shifted);
}

// 构造函数：初始化成员变量并进行参数校验
ofdm_carrier_allocator_cvc_impl::ofdm_carrier_allocator_cvc_impl(
    int fft_len,
    const std::vector<std::vector<int>>& occupied_carriers,
    const std::vector<std::vector<int>>& pilot_carriers,
    const std::vector<std::vector<gr_complex>>& pilot_symbols,
    const std::vector<std::vector<gr_complex>>& sync_words,
    const std::string& len_tag_key,
    const bool output_is_shifted)
    // 初始化父类tagged_stream_block：指定块名称、输入输出签名（输入1路复数，输出1路复数数组，长度为fft_len）
    : tagged_stream_block("ofdm_carrier_allocator_cvc",
                          io_signature::make(1, 1, sizeof(gr_complex)),
                          io_signature::make(1, 1, sizeof(gr_complex) * fft_len),
                          len_tag_key),
      d_fft_len(fft_len),                       // FFT长度
      d_occupied_carriers(occupied_carriers),   // 数据载波索引
      d_pilot_carriers(pilot_carriers),         // 导频载波索引
      d_pilot_symbols(pilot_symbols),           // 导频符号
      d_sync_words(sync_words),                 // 同步字
      d_symbols_per_set(0),                     // 每组模式包含的数据符号总数
      d_output_is_shifted(output_is_shifted)    // 输出是否移位标志
{
    // 参数校验：数据载波不能为空（必须是二维向量形式，即使为空也要用(())表示）
    if (d_occupied_carriers.empty()) {
        throw std::invalid_argument(
            "Occupied carriers must be of type vector of vector i.e. ((),).");
    }

    // 处理数据载波索引：
    // 1. 转换负索引为正索引（如-1转换为fft_len-1）
    // 2. 检查索引是否在有效范围（0~fft_len）
    // 3. 若输出需要移位，调整索引（将负频率移到右侧，对应FFT的频域移位）
    for (unsigned i = 0; i < d_occupied_carriers.size(); i++) {
        for (unsigned j = 0; j < d_occupied_carriers[i].size(); j++) {
            if (occupied_carriers[i][j] < 0) {
                d_occupied_carriers[i][j] += d_fft_len;  // 负索引转正
            }
            // 检查索引有效性
            if (d_occupied_carriers[i][j] > d_fft_len || d_occupied_carriers[i][j] < 0) {
                throw std::invalid_argument("data carrier index out of bounds");
            }
            // 输出移位调整（如FFT长度为8，索引0~7，移位后对应-4~3转换为0~7）
            if (d_output_is_shifted) {
                d_occupied_carriers[i][j] =
                    (d_occupied_carriers[i][j] + fft_len / 2) % fft_len;
            }
        }
    }

    // 参数校验：导频载波不能为空
    if (d_pilot_carriers.empty()) {
        throw std::invalid_argument(
            "Pilot carriers must be of type vector of vector i.e. ((),).");
    }

    // 处理导频载波索引（同数据载波的处理逻辑）
    for (unsigned i = 0; i < d_pilot_carriers.size(); i++) {
        for (unsigned j = 0; j < d_pilot_carriers[i].size(); j++) {
            if (d_pilot_carriers[i][j] < 0) {
                d_pilot_carriers[i][j] += d_fft_len;  // 负索引转正
            }
            // 检查索引有效性
            if (d_pilot_carriers[i][j] > d_fft_len || d_pilot_carriers[i][j] < 0) {
                throw std::invalid_argument("pilot carrier index out of bounds");
            }
            // 输出移位调整
            if (d_output_is_shifted) {
                d_pilot_carriers[i][j] = (d_pilot_carriers[i][j] + fft_len / 2) % fft_len;
            }
        }
    }

    // 参数校验：导频符号不能为空
    if (d_pilot_symbols.empty()) {
        throw std::invalid_argument(
            "Pilot symbols must be of type vector of vector i.e. ((),).");
    }

    // 校验导频载波与导频符号数量是否匹配（每组导频的载波数需等于符号数）！！！！！！！！！！！！！！！！！
    for (unsigned i = 0; i < std::max(d_pilot_carriers.size(), d_pilot_symbols.size());
         i++) {
        if (d_pilot_carriers[i % d_pilot_carriers.size()].size() !=
            d_pilot_symbols[i % d_pilot_symbols.size()].size()) {
            throw std::invalid_argument("pilot_carriers do not match pilot_symbols");
        }
    }

    // 校验同步字长度是否与FFT长度一致（同步字需占满一个OFDM符号）！！！！！！！！！！！！！！！！！！
    for (unsigned i = 0; i < d_sync_words.size(); i++) {
        if (d_sync_words[i].size() != (unsigned)d_fft_len) {
            throw std::invalid_argument("sync words must be fft length");
        }
    }

    // 计算每组模式包含的数据符号总数（用于速率调整）
    for (unsigned i = 0; i < d_occupied_carriers.size(); i++) {
        d_symbols_per_set += d_occupied_carriers[i].size();
    }

    // 设置标签传播策略：不自动传播标签（手动处理）
    set_tag_propagation_policy(TPP_DONT);
    // 设置输入输出速率比：输出符号数/输入符号数 = 每组模式数 / 每组数据符号总数
    set_relative_rate((uint64_t)d_symbols_per_set, (uint64_t)d_occupied_carriers.size());
}

// 析构函数：空实现（无动态内存需要释放）
ofdm_carrier_allocator_cvc_impl::~ofdm_carrier_allocator_cvc_impl() {}

// 计算输出流长度：根据输入符号数计算输出OFDM符号数（包含同步字）
// 参数ninput_items：输入符号数
int ofdm_carrier_allocator_cvc_impl::calculate_output_stream_length(
    const gr_vector_int& ninput_items)
{
    int nin = ninput_items[0];  // 输入符号总数
    // 完整组的输出符号数：(输入符号数 / 每组数据符号数) * 每组模式数
    int nout = (nin / d_symbols_per_set) * d_occupied_carriers.size();
    int k = 0;
    // 处理剩余符号：累加剩余符号可填充的模式数
    for (int i = 0; i < nin % d_symbols_per_set; k++) {
        nout++;  // 每填充一个模式，输出符号数+1
        i += d_occupied_carriers[k % d_occupied_carriers.size()].size();  // 累加当前模式的数据符号数
    }
    // 总输出长度 = 数据OFDM符号数 + 同步字数量（每个同步字占一个OFDM符号）
    return nout + d_sync_words.size();
}

// 核心处理函数：将输入数据符号分配到OFDM符号的指定载波，插入导频和同步字
// 参数说明：
// - noutput_items：输出缓存可容纳的OFDM符号数
// - ninput_items：输入符号数
// - input_items：输入数据指针（复数符号）
// - output_items：输出数据指针（OFDM符号块，每个块包含fft_len个复数）
int ofdm_carrier_allocator_cvc_impl::work(int noutput_items,
                                          gr_vector_int& ninput_items,
                                          gr_vector_const_void_star& input_items,
                                          gr_vector_void_star& output_items)
{
    const gr_complex* in = (const gr_complex*)input_items[0];  // 输入数据指针
    gr_complex* out = (gr_complex*)output_items[0];  // 输出数据指针
    std::vector<tag_t> tags;  // 用于存储输入标签

    // 初始化输出缓冲区为0（未使用的子载波填0）
    memset((void*)out, 0x00, sizeof(gr_complex) * d_fft_len * noutput_items);

    // 复制同步字到输出（每个同步字占一个OFDM符号）
    for (unsigned i = 0; i < d_sync_words.size(); i++) {
        memcpy((void*)out, (void*)&d_sync_words[i][0], sizeof(gr_complex) * d_fft_len);
        out += d_fft_len;  // 移动输出指针到下一个OFDM符号
    }

    // 处理数据符号：分配到对应的OFDM子载波
    long n_ofdm_symbols = 0;  // 已生成的数据OFDM符号数
    int curr_set = 0;  // 当前使用的模式索引（循环使用d_occupied_carriers）
    int symbols_to_allocate = d_occupied_carriers[0].size();  // 当前模式需要分配的数据符号数
    int symbols_allocated = 0;  // 当前模式已分配的数据符号数

    for (int i = 0; i < ninput_items[0]; i++) {  // 遍历所有输入符号
        if (symbols_allocated == 0) {  // 开始一个新的OFDM符号
            // 获取当前模式对应的输入符号范围的标签（用于标记帧信息等）
            get_tags_in_range(
                tags,
                0,  // 输入端口0
                nitems_read(0) + i,  // 起始索引（当前已读输入数 + 当前输入索引）
                nitems_read(0) + std::min(i + symbols_to_allocate, (int)ninput_items[0])  // 结束索引
            );
            // 将标签复制到输出对应的OFDM符号（同步字之后）
            for (unsigned t = 0; t < tags.size(); t++) {
                add_item_tag(0,  // 输出端口0
                             nitems_written(0) + n_ofdm_symbols + d_sync_words.size(),  // 标签位置（同步字后第n_ofdm_symbols个符号）
                             tags[t].key,  // 标签键
                             tags[t].value);  // 标签值
            }
            n_ofdm_symbols++;  // 数据OFDM符号数+1
        }

        // 将输入符号分配到当前OFDM符号的指定子载波
        out[(n_ofdm_symbols - 1) * d_fft_len +  // 当前OFDM符号的起始位置
            d_occupied_carriers[curr_set][symbols_allocated]]  // 当前模式的第symbols_allocated个子载波
            = in[i];  // 输入符号值

        symbols_allocated++;  // 已分配符号数+1

        // 若当前模式的符号已分配完，切换到下一个模式
        if (symbols_allocated == symbols_to_allocate) {
            curr_set = (curr_set + 1) % d_occupied_carriers.size();  // 循环切换模式
            symbols_to_allocate = d_occupied_carriers[curr_set].size();  // 更新下一个模式的符号数
            symbols_allocated = 0;  // 重置已分配计数
        }
    }

    // 插入导频符号到对应的子载波
    for (int i = 0; i < n_ofdm_symbols; i++) {  // 遍历所有数据OFDM符号
        // 循环使用导频模式（i % 模式数）
        for (unsigned k = 0; k < d_pilot_carriers[i % d_pilot_carriers.size()].size();
             k++) {
            // 导频符号位置 = 当前OFDM符号起始位置 + 导频子载波索引
            out[i * d_fft_len + d_pilot_carriers[i % d_pilot_carriers.size()][k]] =
                d_pilot_symbols[i % d_pilot_symbols.size()][k];  // 导频符号值
        }
    }

    // 返回总输出OFDM符号数（数据符号数 + 同步字数量）
    return n_ofdm_symbols + d_sync_words.size();
}

} // namespace digital
} // namespace gr
/* -*- c++ -*- */