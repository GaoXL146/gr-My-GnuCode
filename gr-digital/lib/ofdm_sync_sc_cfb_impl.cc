/* -*- c++ -*- */
/*
 * Copyright 2013 Free Software Foundation, Inc.
 *
 * This file is part of GNU Radio
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 */


// Schmidl & Cox算法实现，是个Hier模块，没有留图，纯C++写的，有大量的数学运算
// 具体原理可根据Matlab代码学习
// 参考https://cloud.tencent.com/developer/article/2413337


#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "ofdm_sync_sc_cfb_impl.h"
#include <gnuradio/io_signature.h>

// 所需子模块头文件
#include <gnuradio/blocks/complex_to_arg.h>
#include <gnuradio/blocks/complex_to_mag_squared.h>
#include <gnuradio/blocks/conjugate_cc.h>
#include <gnuradio/blocks/delay.h>
#include <gnuradio/blocks/divide.h>
#include <gnuradio/blocks/multiply.h>
#include <gnuradio/blocks/sample_and_hold.h>
#include <gnuradio/filter/fir_filter_blk.h>

namespace gr {
namespace digital {

ofdm_sync_sc_cfb::sptr
ofdm_sync_sc_cfb::make(int fft_len, int cp_len, bool use_even_carriers, float threshold)
{
    return gnuradio::make_block_sptr<ofdm_sync_sc_cfb_impl>(
        fft_len, cp_len, use_even_carriers, threshold);
}


// 构造函数：初始化各个处理块并连接它们
ofdm_sync_sc_cfb_impl::ofdm_sync_sc_cfb_impl(int fft_len,				// FFT（快速傅立叶变换）的长度 
                                             int cp_len,				// CP的长度
                                             bool use_even_carriers,	// 一个布尔值，指示是否使用偶数子载波
                                             float threshold)			// 用于检测峰值的阈值
    : hier_block2("ofdm_sync_sc_cfb",
                  io_signature::make(1, 1, sizeof(gr_complex)),
#ifndef SYNC_ADD_DEBUG_OUTPUT
                  io_signature::make2(2, 2, sizeof(float), sizeof(unsigned char)))
#else
                  io_signature::make3(
                      3, 3, sizeof(float), sizeof(unsigned char), sizeof(float)))
#endif
{

// 处理组件，代码创建了多个处理块，并且将这些块相互连接，形成数据处理的流程
    std::vector<float> ma_taps(fft_len / 2, 1.0);	// 被用作一个滑动平均（Moving Average, MA）滤波器的系数
    gr::blocks::delay::sptr delay(	                // 接收输入信号并将其延迟 fft_len / 2个样本。这用于创建与原始信号相比有一定时间偏移的信号
        gr::blocks::delay::make(sizeof(gr_complex), fft_len / 2));	
    gr::blocks::conjugate_cc::sptr delay_conjugate(gr::blocks::conjugate_cc::make());	// 取延迟信号的共轭，这在信号处理中用于某些相关计算
    gr::blocks::multiply_cc::sptr delay_corr(gr::blocks::multiply_cc::make());	        // 将原始信号与延迟并共轭处理后的信号相乘，用于计算相关性，这是同步算法的一部分
    gr::filter::fir_filter_ccf::sptr delay_ma(gr::filter::fir_filter_ccf::make(	        // 对上述乘积的结果应用滑动平均滤波器，滤波器的系数根据use_even_carriers确定为1或-1
        1, std::vector<float>(fft_len / 2, use_even_carriers ? 1.0 : -1.0)));
    gr::blocks::complex_to_mag_squared::sptr delay_magsquare(	                        // 计算滤波后信号的幅度的平方，这有助于后续的峰值检测
        gr::blocks::complex_to_mag_squared::make());
    gr::blocks::divide_ff::sptr delay_normalize(gr::blocks::divide_ff::make());	        // 将上述幅度平方与一个标准化信号相除，以调整不同条件下的信号级别

    gr::blocks::complex_to_mag_squared::sptr normalizer_magsquare(	                    // 用于计算复数输入信号的幅度的平方
        gr::blocks::complex_to_mag_squared::make());
    gr::filter::fir_filter_fff::sptr normalizer_ma(		// 创建一个FIR滤波器实例，它的滤波器系数是一个大小为 fft_len 的向量，每个元素值为0.5
        gr::filter::fir_filter_fff::make(1, std::vector<float>(fft_len, 0.5)));
    gr::blocks::multiply_ff::sptr normalizer_square(gr::blocks::multiply_ff::make());	// 该乘法块用于将两个浮点数输入信号逐点相乘

// 同步和频率估计
    gr::blocks::complex_to_arg::sptr peak_to_angle(gr::blocks::complex_to_arg::make());	// 将复数信号转换为其相角，用于频率误差的估计
    gr::blocks::sample_and_hold_ff::sptr sample_and_hold(	    // 在检测到峰值时，保持当前的频率估计值，直到下一个峰值被检测到
        gr::blocks::sample_and_hold_ff::make());
// 峰值检测
    gr::blocks::plateau_detector_fb::sptr plateau_detector(	    // 根据设置的阈值来检测峰值，这是确定信号同步点的关键步骤。
        gr::blocks::plateau_detector_fb::make(cp_len, threshold));

    // store plateau detector for use in callback setting threshold
    d_plateau_detector = plateau_detector;

// 连接组件，将所有这些组件按照处理逻辑连接起来。这包括将信号从一个块传输到另一个块，确保信号流能够按照设计的路径正确流动。
    // Delay Path
    connect(self(), 0, delay, 0);				// 连接源自身到延迟块
    connect(delay, 0, delay_conjugate, 0);		// 连接延迟块到共轭块
    connect(delay_conjugate, 0, delay_corr, 1);	// 连接共轭块到乘法块的第二个输入
    connect(self(), 0, delay_corr, 0);			// 连接源自身到乘法块的第一个输入
    connect(delay_corr, 0, delay_ma, 0);		// 连接乘法块到移动平均滤波器块
    connect(delay_ma, 0, delay_magsquare, 0);	// 连接移动平均滤波器块到幅度平方块
    connect(delay_magsquare, 0, delay_normalize, 0);	// 连接幅度平方块到归一化块
    // Energy Path
    connect(self(), 0, normalizer_magsquare, 0);	// 从源自身到能量平方块
    connect(normalizer_magsquare, 0, normalizer_ma, 0);	// 从能量平方块到移动平均滤波器
    connect(normalizer_ma, 0, normalizer_square, 0);	// 从移动平均滤波器到乘法块（第一个输入）
    connect(normalizer_ma, 0, normalizer_square, 1);	// 从移动平均滤波器到乘法块（第二个输入）
    connect(normalizer_square, 0, delay_normalize, 1);	// 从乘法块到归一化块
    // Fine frequency estimate (output 0)
    connect(delay_ma, 0, peak_to_angle, 0);	// 将delay_ma（移动平均滤波器）的输出连接到peak_to_angle块的输入
    connect(peak_to_angle, 0, sample_and_hold, 0);	// 从相位转换块到采样保持块
    connect(sample_and_hold, 0, self(), 0);		// 从采样保持块到层次块的输出
    // Peak detect (output 1)
    connect(delay_normalize, 0, plateau_detector, 0);	// 从归一化块到平台检测器
    connect(plateau_detector, 0, sample_and_hold, 1);	// 从平台检测器到采样保持块（第二输入）
    connect(plateau_detector, 0, self(), 1);	// 从平台检测器到层次块的第二输出
#ifdef SYNC_ADD_DEBUG_OUTPUT
    // Debugging: timing metric (output 2)
    connect(delay_normalize, 0, self(), 2);	// 将delay_normalize块的输出连接到层次块的第三个输出端口
#endif
}

ofdm_sync_sc_cfb_impl::~ofdm_sync_sc_cfb_impl() {}

void ofdm_sync_sc_cfb_impl::set_threshold(float threshold)
{
    d_plateau_detector->set_threshold(threshold);
}

float ofdm_sync_sc_cfb_impl::threshold() const { return d_plateau_detector->threshold(); }

} /* namespace digital */
} /* namespace gr */
