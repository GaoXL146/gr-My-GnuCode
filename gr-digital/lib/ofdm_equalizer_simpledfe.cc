/* -*- c++ -*- */
/* Copyright 2012 Free Software Foundation, Inc.
 *
 * This file is part of GNU Radio
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <gnuradio/digital/ofdm_equalizer_simpledfe.h>

namespace gr {
namespace digital {

ofdm_equalizer_simpledfe::sptr
ofdm_equalizer_simpledfe::make(int fft_len,
                               const gr::digital::constellation_sptr& constellation,
                               const std::vector<std::vector<int>>& occupied_carriers,
                               const std::vector<std::vector<int>>& pilot_carriers,
                               const std::vector<std::vector<gr_complex>>& pilot_symbols,
                               int symbols_skipped,
                               float alpha,
                               bool input_is_shifted,
                               bool enable_soft_output)
{
    return ofdm_equalizer_simpledfe::sptr(
        new ofdm_equalizer_simpledfe(fft_len,
                                     constellation,
                                     occupied_carriers,
                                     pilot_carriers,
                                     pilot_symbols,
                                     symbols_skipped,
                                     alpha,
                                     input_is_shifted,
                                     enable_soft_output));
}

ofdm_equalizer_simpledfe::ofdm_equalizer_simpledfe(
    int fft_len,
    const gr::digital::constellation_sptr& constellation,
    const std::vector<std::vector<int>>& occupied_carriers,
    const std::vector<std::vector<int>>& pilot_carriers,
    const std::vector<std::vector<gr_complex>>& pilot_symbols,
    int symbols_skipped,
    float alpha,
    bool input_is_shifted,
    bool enable_soft_output)
    : ofdm_equalizer_1d_pilots(fft_len,
                               occupied_carriers,
                               pilot_carriers,
                               pilot_symbols,
                               symbols_skipped,
                               input_is_shifted),
      d_constellation(constellation),               // 进入constellaion.cc代码
      d_alpha(alpha),
      d_enable_soft_output(enable_soft_output)
{
}


ofdm_equalizer_simpledfe::~ofdm_equalizer_simpledfe() {}


void ofdm_equalizer_simpledfe::equalize(gr_complex* frame,
                                        int n_sym,
                                        const std::vector<gr_complex>& initial_taps,
                                        const std::vector<tag_t>& tags)
/*首先介绍参数
*参数一共是4 个
*第一个参数的类型是复数序列，经过查证，是界面上OFDM Frame Equalizer 的输入input
*第二个参数的类型是整数，经过查证，这个是64，也就是导频的个数
*第三个参数的类型是复数数组，经过查证，是初步估计出来的信道状态情况
*最后一个参数的类型是标记数组，初始化为空数组
*/
{
    if (!initial_taps.empty()) {
        //首先，如果曾经有初步估计出来的信道模型，那就把现在的信道模型先置为老模型
        //（这个模型之后会被更新）
        d_channel_state = initial_taps; 
    }
    // 定义两个用于中转的复数
    gr_complex sym_eq, sym_est;
    bool enable_soft_output = d_enable_soft_output;

    // 对于每个symbol
    for (int i = 0; i < n_sym; i++) {
        // 对于每个子载波
        for (int k = 0; k < d_fft_len; k++) {
        
            // 如果这个子载波没有数据，则直接跳过
            // if (!d_occupied_carriers[k]) {
            // 张志华博士绝妙idea！！！    如果不是数据子载波或导频子载波，跳过，如果是，那需要继续做信道均衡
            if (!d_occupied_carriers[k] && !d_pilot_carriers[d_pilot_carr_set][k]) {
                continue;
            }
            // 如果有数据，那就开始做下面的操作
            // 如果导频不是空数组，并且这个导频针对的是传了数据的载波
            if (!d_pilot_carriers.empty() && d_pilot_carriers[d_pilot_carr_set][k]) {
                // 那么就更新信道模型（就是说这个子载波传了导频，使用这个导频更新信道模型，这就是对原先估计的信道模型的优化）
                d_channel_state[k] = d_alpha * d_channel_state[k] +
                                     (1 - d_alpha) * frame[i * d_fft_len + k] /
                                         d_pilot_symbols[d_pilot_carr_set][k];
                // 更新过信道模型之后，做信道均衡，得到均衡出的信号，把输入的序列对应位置的值就改成信道均衡后的值
                frame[i * d_fft_len + k] = d_pilot_symbols[d_pilot_carr_set][k];
            } 
            // 如果导频是空数据，或者没有有效的导频
            else {
                // 那肯定是没法对原先估计出的信道进行优化了
                // 所以就直接基于原先估计过的信道模型给出信道均衡的值sym_eq作为中转
                sym_eq = frame[i * d_fft_len + k] / d_channel_state[k];
                /* The `map_to_points` function will treat `sym_est` as an array
                * pointer.  This call is "safe" because `map_to_points` is limited
                * by the dimensionality of the constellation. This class calls the
                * `constellation` class default constructor, which initializes the
                * dimensionality value to `1`. Thus, Only the single `gr_complex`
                * value will be dereferenced.
                */


                // --------------d_constellation---------------这一行就是问题所在！！！！！！！
                // （接收端的“信道均衡模块”(OFDM FrameEqualizer Module)，
                // 这个模块不仅仅进行了信道估计和信道均衡，同时进行了
                // 最小距离分析并把含有噪声的点强行“拉回”星座图上的标准映射点。
                // 这个与我们一般意义下理解的“信道均衡”是不同的，一般不会“拉回去”。）
                
                // 这个gnuradio编写的人认为，既然没有通过导频对信道估计进行优化，
                // 那进行的信道均衡肯定是不准的
                // 于是，他用d_constellation里面的decision_maker方法，
                // 把这个e没有估计准确的点强行通过基于最近欧几里得距离的判决域方法，
                // 强行把这个有噪声的估计值给“拉回”星座图上的标准点！
                
                // 这就是为什么星座图不抖动了！
                // 既然明白这个原理了，于是我们可以把这一句进行修改
                
                d_constellation->map_to_points(d_constellation->decision_maker(&sym_eq),&sym_est);
                
                // d_constellation->map_to_points具体功能在constellaion.cc实现
                
                // 上面这句话应该改成下面这句注释中的话！（方法一：清华硕士张腾宇！！！）
                //sym_est = sym_eq;

                // 接下来就是用这个均衡过的值再次优化信道模型
                d_channel_state[k] = d_alpha * d_channel_state[k] +
                                     (1 - d_alpha) * frame[i * d_fft_len + k] / sym_est;
                // 把信道均衡后的值赋给序列，就做完了均衡
                frame[i * d_fft_len + k] = enable_soft_output ? sym_eq : sym_est;

//  ---------------------注意！！！------------------
// 虽然上述办法解决了payload星座图抖动问题，但是并非根本原因，本模块原作者留了一个入参enable_soft_output
// 当enable_soft_output=True,则传sym_eq（抖动）,当enable_soft_output=False,则传sym_est（不抖动）
// 而enable_soft_output是ofdm_equalizer_simpledfe()的最后一个入参（h文件中查看），默认为False,我们只需要将其改为False即可
// 即digital.ofdm_equalizer_simpledfe(fft_len, payload_mod.base(), occupied_carriers, pilot_carriers, pilot_symbols, 1, 0.1, True, True)
               
            }
        }
        // 如果导频序列是空的，那就初始化一下
        if (!d_pilot_carriers.empty()) {
            d_pilot_carr_set = (d_pilot_carr_set + 1) % d_pilot_carriers.size();
        }
    }
}

} /* namespace digital */
} /* namespace gr */

