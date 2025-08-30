/* -*- c++ -*- */
/* Copyright 2012,2018 Free Software Foundation, Inc.
 *
 * This file is part of GNU Radio
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 */

// OFDM帧均衡模块，基于信道估计结果补偿信道失真

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "ofdm_frame_equalizer_vcvc_impl.h"
#include <gnuradio/expj.h>  // 复数指数函数
#include <gnuradio/io_signature.h>
#include <gnuradio/math.h>


// 标签键定义（与信道估计模块对应）
static const pmt::pmt_t CARR_OFFSET_KEY = pmt::mp("ofdm_sync_carr_offset");  // 载波偏移标签
static const pmt::pmt_t CHAN_TAPS_KEY = pmt::mp("ofdm_sync_chan_taps");      // 信道抽头标签

namespace gr {
namespace digital {


//ofdm_equalizer_base::sptr equalizer，声明了一个名为equalizer的变量，其类型是指向ofdm_equalizer_base基类的智能指针
// 因此找到ofdm_equalizer_base.cc
ofdm_frame_equalizer_vcvc::sptr
ofdm_frame_equalizer_vcvc::make(ofdm_equalizer_base::sptr equalizer,  
                                int cp_len,
                                const std::string& tsb_key,
                                bool propagate_channel_state,
                                int fixed_frame_len)      // 固定帧长度 （默认1）
{
    return gnuradio::make_block_sptr<ofdm_frame_equalizer_vcvc_impl>(
        equalizer, cp_len, tsb_key, propagate_channel_state, fixed_frame_len);
}


// 初始化函数
ofdm_frame_equalizer_vcvc_impl::ofdm_frame_equalizer_vcvc_impl(
    ofdm_equalizer_base::sptr equalizer,
    int cp_len,
    const std::string& tsb_key,
    bool propagate_channel_state,
    int fixed_frame_len)
    : tagged_stream_block(
          "ofdm_frame_equalizer_vcvc",
          // 输入签名：1个端口，每个符号大小为FFT长度（复数）
          io_signature::make(1, 1, sizeof(gr_complex) * equalizer->fft_len()),
          // 输出签名：1个端口，同上
          io_signature::make(1, 1, sizeof(gr_complex) * equalizer->fft_len()),
          tsb_key),
      d_fft_len(equalizer->fft_len()),
      d_cp_len(cp_len),
      d_eq(equalizer),      // 均衡器实例（如LS、LMS等算法）
      d_propagate_channel_state(propagate_channel_state),
      d_fixed_frame_len(fixed_frame_len),
      d_channel_state(equalizer->fft_len(), gr_complex(1, 0))      // 信道状态（初始化为1）
{

    // 合法性检查：必须指定帧长度标签或固定帧长度
    if (tsb_key.empty() && fixed_frame_len == 0) {
        throw std::invalid_argument("68 必须指定帧长度标签或固定帧长度！");
    }
    if (d_fixed_frame_len < 0) {
        throw std::invalid_argument("71 帧长度不能为负！");
    }
    if (d_fixed_frame_len) {
        set_output_multiple(d_fixed_frame_len);
    }
    set_relative_rate(1, 1);
    // Really, we have TPP_ONE_TO_ONE, but the channel state is not propagated
    set_tag_propagation_policy(TPP_DONT);
}


// 析构函数
ofdm_frame_equalizer_vcvc_impl::~ofdm_frame_equalizer_vcvc_impl() {}


// 解析帧长度标签：确定所需输入长度
void ofdm_frame_equalizer_vcvc_impl::parse_length_tags(
    const std::vector<std::vector<tag_t>>& tags, gr_vector_int& n_input_items_reqd)
{
    if (d_fixed_frame_len) {
        n_input_items_reqd[0] = d_fixed_frame_len;  // 固定帧长度
    } else {
    // 从标签中读取帧长度，一般到不了这
        for (unsigned k = 0; k < tags[0].size(); k++) {
            if (tags[0][k].key == pmt::string_to_symbol(d_length_tag_key_str)) {
                n_input_items_reqd[0] = pmt::to_long(tags[0][k].value);
            }
        }
    }
}



// 主工作函数：对输入帧进行均衡
int ofdm_frame_equalizer_vcvc_impl::work(int noutput_items,
                                         gr_vector_int& ninput_items,
                                         gr_vector_const_void_star& input_items,
                                         gr_vector_void_star& output_items)
{
    const gr_complex* in = (const gr_complex*)input_items[0];  // 输入符号（数据符号，仅作了信道估计，数据没变）
    gr_complex* out = (gr_complex*)output_items[0];            // 输出均衡后的符号
    int carrier_offset = 0;					  				   // 载波偏移初始化（从标签获取）
    int frame_len = 0;
    if (d_fixed_frame_len) {
        frame_len = d_fixed_frame_len;     // 帧长度
    } else {
        frame_len = ninput_items[0];
    }


    // 1. 从标签中读取信道状态（信道抽头和载波偏移）
    std::vector<tag_t> tags;
    get_tags_in_window(tags, 0, 0, 1);      // 读取帧起始处的标签
    for (unsigned i = 0; i < tags.size(); i++) {
        if (pmt::symbol_to_string(tags[i].key) == "ofdm_sync_chan_taps") {
            d_channel_state = pmt::c32vector_elements(tags[i].value);      // 信道抽头
        }
        if (pmt::symbol_to_string(tags[i].key) == "ofdm_sync_carr_offset") {
            carrier_offset = pmt::to_long(tags[i].value);                  // 载波偏移
        }
    }


    // Copy the frame and the channel state vector such that the symbols are shifted to
    // the correct position
    // 2. 补偿载波偏移导致的符号移位
    // 补零可将有效子载波移回原始位置，与本地参考符号的子载波索引对齐。
    // eg：假设原始发送子载波为[A,B,C,D]，因负向偏移 1，接收符号移位后为：in=[B,C,D,X] ，X为无效值（超出原始范围）
    // out=[0,B,C,D] ，左侧补零后，子载波位置恢复对齐
    if (carrier_offset < 0) {
    	// 负偏移（向左移了）：左侧补零（顶回右边）
        memset((void*)out, 0x00, sizeof(gr_complex) * (-carrier_offset));
        memcpy((void*)&out[-carrier_offset],
               (void*)in,
               sizeof(gr_complex) * (d_fft_len * frame_len + carrier_offset));
    } else {
    	// 正偏移（向右移了）：右侧补零（顶回左边）
        memset((void*)(out + d_fft_len * frame_len - carrier_offset),
               0x00,
               sizeof(gr_complex) * carrier_offset);
        memcpy((void*)out,
               (void*)(in + carrier_offset),
               sizeof(gr_complex) * (d_fft_len * frame_len - carrier_offset));
    }


    // 3. 补偿载波偏移导致的相位旋转
    gr_complex phase_correction;
    for (int i = 0; i < frame_len; i++) {
    
    	// 相位校正因子：exp(-j*2π*carrier_offset*cp_len/fft_len*(i+1))
        phase_correction = gr_expj(-(2.0 * GR_M_PI) * carrier_offset * d_cp_len / d_fft_len * (i + 1));
        for (int k = 0; k < d_fft_len; k++) {
            out[i * d_fft_len + k] *= phase_correction;      // 应用相位校正
            // 载波频率偏移是整体频偏，对所有子载波的影响是相同的（仅随符号索引 i 累积）。
            // 因此代码中对第 i 个符号的所有子载波 k 统一应用校正
        }
    }



    // 4. 执行均衡（核心步骤）
    d_eq->reset();             // 重置均衡器状态
    
    // 调用均衡器算法：out = 均衡后符号，使用d_channel_state初始化
    d_eq->equalize(out, frame_len, d_channel_state, tags);           // 这里需要跳到ofdm_equalizer_simpledfe中查看
    d_eq->get_channel_state(d_channel_state);        // 更新信道状态
    
    
        // equalize函数在ofdm_equalizer_simpledfe（孙子）中定义
        // 而从ofdm_equalizer_simpledfe.h中可以看出，ofdm_equalizer_simpledfe是继承自ofdm_equalizer_1d_pilots（儿子）
        // 最终找到ofdm_equalizer_id_pilots是在ofdm_equalizer_base（爸爸）中定义的。
        // 注意所有的impl文件，为真正执行的文件，就是要调用上面说的这些爸爸/儿子/孙子类。
        
        
    // 5. 修正信道状态的相位（累积帧内相位偏移）
    // 一帧处理完成后，将整个帧的总相位旋转量补偿到信道状态中，确保下一次处理新帧时，信道状态的相位基准与新帧的相位一致
    // 也就是说，帧1的相位是在帧0的相位基准上进行矫正的，那么帧2的相位应该在帧1的相位基准上进行矫正
    // 这一步骤就是为了更新得到帧1的相位基准，方便后续帧的信道均衡
    phase_correction =
        gr_expj((2.0 * GR_M_PI) * carrier_offset * d_cp_len / d_fft_len * frame_len);
    for (int k = 0; k < d_fft_len; k++) {
        d_channel_state[k] *= phase_correction;
    }



    // 6. 传播标签（过滤掉信道相关标签和帧长度标签）
    get_tags_in_window(tags, 0, 0, frame_len);
    for (size_t i = 0; i < tags.size(); i++) {
        if (tags[i].key != CHAN_TAPS_KEY && tags[i].key != pmt::mp(d_length_tag_key_str)) {
            add_item_tag(0, tags[i]);      // 传播其他标签
        }
    }



    // 7. 若需要，传播更新后的信道状态
    if (d_propagate_channel_state) {
        add_item_tag(0,
                     nitems_written(0),
                     pmt::string_to_symbol("ofdm_sync_chan_taps"),    // CHAN_TAPS_KEY
                     pmt::init_c32vector(d_fft_len, d_channel_state));
    }


    // 8. 消耗输入（固定帧长度模式）
    if (d_fixed_frame_len && d_length_tag_key_str.empty()) {
        consume_each(frame_len);
    }

    return frame_len;     // 返回输出帧长度
}

} /* namespace digital */
} /* namespace gr */
