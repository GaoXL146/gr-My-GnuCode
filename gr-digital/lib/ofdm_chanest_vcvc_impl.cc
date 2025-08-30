/* -*- c++ -*- */
/*
 * Copyright 2012,2013 Free Software Foundation, Inc.
 *
 * This file is part of GNU Radio
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "ofdm_chanest_vcvc_impl.h"
#include <gnuradio/io_signature.h>

namespace gr {
namespace digital {

// 添加打印，0开启，1或者更大则关闭
int count2 = 0;

ofdm_chanest_vcvc::sptr
ofdm_chanest_vcvc::make(const std::vector<gr_complex>& sync_symbol1,
                        const std::vector<gr_complex>& sync_symbol2,
                        int n_data_symbols,    // 数据符号1个
                        int eq_noise_red_len,
                        int max_carr_offset,    // 3个，可大
                        bool force_one_sync_symbol)
{
    return gnuradio::make_block_sptr<ofdm_chanest_vcvc_impl>(sync_symbol1,
                                                             sync_symbol2,
                                                             n_data_symbols,
                                                             eq_noise_red_len,
                                                             max_carr_offset,
                                                             force_one_sync_symbol);
}


// 初始化函数，仅运行一次
ofdm_chanest_vcvc_impl::ofdm_chanest_vcvc_impl(
    const std::vector<gr_complex>& sync_symbol1,
    const std::vector<gr_complex>& sync_symbol2,
    int n_data_symbols,
    int eq_noise_red_len,
    int max_carr_offset,
    bool force_one_sync_symbol)
    : block("ofdm_chanest_vcvc",
            io_signature::make(1, 1, sizeof(gr_complex) * sync_symbol1.size()),
            io_signature::make(1, 2, sizeof(gr_complex) * sync_symbol1.size())),
      d_fft_len(sync_symbol1.size()),
      d_n_data_syms(n_data_symbols),         // 数据符号数
      d_n_sync_syms(1),                      // 同步符号数（默认1个）
      d_eq_noise_red_len(eq_noise_red_len),
      d_ref_sym((!sync_symbol2.empty() && !force_one_sync_symbol) ? sync_symbol2
                                                                  : sync_symbol1),    // 这里为sync_symbol2
      d_corr_v(sync_symbol2),      // 相关计算
      d_known_symbol_diffs(0, 0),    // force_one_sync_symbol = True时使用
      d_new_symbol_diffs(0, 0),      // 同上
      d_first_active_carrier(0),                          // 第一个活跃子载波索引
      d_last_active_carrier(sync_symbol2.size() - 1),     // 最后一个活跃子载波索引
      d_interpolate(false)
{
    // 计算第一个活跃子载波（从前往后）
    for (int i = 0; i < d_fft_len; i++) {
        if (d_ref_sym[i] != gr_complex(0, 0)) {
            d_first_active_carrier = i;
            break;
        }
    }
    // 计算最后一个活跃子载波（从后往前）
    for (int i = d_fft_len - 1; i >= 0; i--) {
        if (d_ref_sym[i] != gr_complex(0, 0)) {
            d_last_active_carrier = i;
            break;
        }
    }

    // 合法检查
    if (!sync_symbol2.empty()) {
        if (sync_symbol1.size() != sync_symbol2.size()) {
            throw std::invalid_argument("同步符号长度必须相等！");
        }
        if (!force_one_sync_symbol) {   
            d_n_sync_syms = 2;
        }
    } else {
        if (sync_symbol1[d_first_active_carrier + 1] == gr_complex(0, 0)) {
            d_last_active_carrier++;
            d_interpolate = true;
        }
    }


    // 配置粗频偏估计范围
    // Allow all possible values:
    // 注意这里是按照对称的子载波算的，记住前6个和后5个为保护带
	// 按照正的算，第一个d_first_active_carrier=6+1=7（跳过保护带）,d_last_active_carrier=64-5-1=58
	// 下面按照对称算，一个道理
    d_max_neg_carr_offset = -d_first_active_carrier;                  // 最大负偏移   -6
    d_max_pos_carr_offset = d_fft_len - d_last_active_carrier - 1;    // 最大正偏移    5
    
    // 减少偏移范围 -6，5  到  -2，2
    if (max_carr_offset != -1) {   // 设为3,一定可以进入
        d_max_neg_carr_offset = std::max(-max_carr_offset, d_max_neg_carr_offset);    // max(-3,-6) = -3
        d_max_pos_carr_offset = std::min(max_carr_offset, d_max_pos_carr_offset);     // min(3,5) = 3
    }
    // 确保偏移为偶数（子载波偏移通常为偶数，避免频谱混叠）
    if (d_max_neg_carr_offset % 2)  
        d_max_neg_carr_offset++;      // 若负向偏移为奇数（如 - 3），则加 1 变为偶数（-2）
    if (d_max_pos_carr_offset % 2)
        d_max_pos_carr_offset--;      // 若正向偏移为奇数（如 3），则减 1 变为偶数（2）

    std::cout<< "ofdm_chanest_vcvc_impl 115 只打印一次无需控制次数： max_carr_offset = " << max_carr_offset << "， d_max_neg_carr_offset = " << d_max_neg_carr_offset << "， d_max_pos_carr_offset = " << d_max_pos_carr_offset << std::endl;    // 这里打印出来3 -2 2，也就是schmidl & cox的结果的平台，前后可以各让两个载波


    // 双同步符号模式：预计算相关向量d_corr_v = sync_symbol2 / sync_symbol1
    if (d_n_sync_syms == 2) {
        for (int i = 0; i < d_fft_len; i++) {
            if (sync_symbol1[i] == gr_complex(0, 0)) {
                d_corr_v[i] = gr_complex(0, 0);    // 被除数不能为0

				if(count2<1){
					std::cout << "124 d_corr_v[i] = " << d_corr_v[i] << ", i = " << i << std::endl;}

            } else {
                
				if(count2<1){
					std::cout<< "130 d_corr_v[i] = " << d_corr_v[i] << ", i = " << i << ", sync_symbol1[i] = " << sync_symbol1[i] << ", sync_symbol2[i] = " << sync_symbol2[i] << std::endl;}

				// 本来d_corr_v = sync_symbol2 ， 现在 d_corr_v = sync_symbol2 / sync_symbol1
				d_corr_v[i] /= sync_symbol1[i];   // s*conj(x) = (s/x)*系数,这里预计算

				if(count2<1){
					std::cout<< "136 d_corr_v[i] = " << d_corr_v[i] << ", i = " << i << ", sync_symbol1[i] = " << sync_symbol1[i] << ", sync_symbol2[i] = " << sync_symbol2[i] << std::endl;}
            }
        }
    } else {
    // 单同步符号模式：预计算已知符号差分（用于频偏估计）
        d_corr_v.resize(0, 0);
        d_known_symbol_diffs.resize(d_fft_len, 0);
        d_new_symbol_diffs.resize(d_fft_len, 0);
        for (int i = d_first_active_carrier;
             i < d_last_active_carrier - 2 && i < d_fft_len - 2;
             i += 2) {
            d_known_symbol_diffs[i] = std::norm(sync_symbol1[i] - sync_symbol1[i + 2]);
        }
    }


    // 配置输出倍数和速率（输入包含同步符号+数据符号，输出仅数据符号）
    set_output_multiple(d_n_data_syms);
    set_relative_rate((uint64_t)d_n_data_syms, (uint64_t)(d_n_data_syms + d_n_sync_syms));
    set_tag_propagation_policy(TPP_DONT);

	if(count2<1){
		std::cout<< "158 d_n_data_syms = " << d_n_data_syms << "d_n_sync_syms = " << d_n_sync_syms << std::endl;}
    // 这里打印1 2,加起来是3,对应Demux模块的第一个参数3
}



// 析构函数
ofdm_chanest_vcvc_impl::~ofdm_chanest_vcvc_impl() {}



// forecast()函数，用于约定输入输出关系
// 如果输入与输出是1:1的关系，则不需要该函数，如果不是（例如本模块），则需要
// 比如该模块的要输出一个data_syms，输入就必须有3个symbol（包含两个sync_syms）
void ofdm_chanest_vcvc_impl::forecast(int noutput_items,
                                      gr_vector_int& ninput_items_required)
{
// 输出noutput_items个数据符号时，需要输入 (noutput_items / 数据符号数) * (数据符号数 + 同步符号数) 个符号
    ninput_items_required[0] =
        (noutput_items / d_n_data_syms) * (d_n_data_syms + d_n_sync_syms);
		
		if(count2<1){
			std::cout<< "180 ninput_items_required[0] = " << ninput_items_required[0] << "noutput_items = " << noutput_items << std::endl;}
}


// 核心函数1：get_carr_offset()函数，计算载波偏移g，g是偏移的载波数，不是频率！！！
// 如果得到g=2,则表示偏移 2 个子个子载波间隔），其对应的频率偏移为：Δf=g*B/N（B是带宽，N是子载波个数，B/N是子载波间隔)
int ofdm_chanest_vcvc_impl::get_carr_offset(const gr_complex* sync_sym1,    // 接收的第一个同步符号（不同于初始化的参数，那个是理论值，这是真实值）
                                            const gr_complex* sync_sym2)    // 接收的第二个同步符号
{
    int carr_offset = 0;
    if (!d_corr_v.empty()) {

        // Use Schmidl & Cox method
		// 这也就是为什么该模块又把sync_sym1加上了，明明在前面已经有Schmidl & Cox模块进行粗频偏估计了
		// 原因是前面算的粗频偏，不知为何，没告诉该模块，所以该模块又重新算了一遍（GNU Radio有很多类似的缺陷！！！）
        float Bg_max = 0;

        // g here is 2g in the paper   // 遍历所有可能的偏移量g（步长为2）  -2 0 2
        for (int g = d_max_neg_carr_offset; g <= d_max_pos_carr_offset; g += 2) {
            gr_complex tmp = gr_complex(0, 0);      
            for (int k = 0; k < d_fft_len; k++) {
                if (d_corr_v[k] != gr_complex(0, 0)) {

					if(count2<1){
						std::cout<< "204 g = " << g << ", k = " << k << ", sync_sym1[k + g] = " << sync_sym1[k + g] << ", d_corr_v[k] = " << d_corr_v[k] << ", sync_sym2[k + g] = " << sync_sym2[k + g] << std::endl;}

                    tmp += std::conj(sync_sym1[k + g]) * std::conj(d_corr_v[k]) *
                           sync_sym2[k + g];    
		
		// d_corr_v = sync_symbol2 / sync_symbol1
		// 所以这里，conj(真实sync_sym1(-2)) * (conj(理论sync_symbol2) / conj(理论sync_symbol1))  * 真实sync_sym2(-2)
		// 由于s*1/(conj(x)) = s*x*系数，所以上式变为：conj(真实sym1(-2))*理论sym1*真实sym2(-2)*conj(理论sym2) 
		// 理论的sym为实数1或-1,如果真实sym没有频偏，则应该也为实数，那么两者相乘应该也为实数，如果结果不为实数，证明真实sym为虚数，也就是存在频偏
               
				}
            }
            
            // 记录最大相关性对应的偏移
            if (std::abs(tmp) > Bg_max) {
                Bg_max = std::abs(tmp);
                carr_offset = g;  

            }
        }
        if(count2<1){
		    std::cout<< "225 carr_offset = " << carr_offset << ", Bg_max = " << Bg_max << std::endl;}
    } else {
    // 这里是但同步符号模式（进不来）
    std::cout<< "226 不应该进入此处 = " << ", d_corr_v.empty() " << d_corr_v.empty() << std::endl;
        // Correlate
        std::fill(d_new_symbol_diffs.begin(), d_new_symbol_diffs.end(), 0);
        for (int i = 0; i < d_fft_len - 2; i++) {
            d_new_symbol_diffs[i] = std::norm(sync_sym1[i] - sync_sym1[i + 2]);
        }

        float sum;
        float max = 0;
        for (int g = d_max_neg_carr_offset; g <= d_max_pos_carr_offset; g += 2) {
            sum = 0;
            for (int j = 0; j < d_fft_len; j++) {
                if (d_known_symbol_diffs[j]) {
                    sum += (d_known_symbol_diffs[j] * d_new_symbol_diffs[j + g]);
                }
                if (sum > max) {
                    max = sum;
                    carr_offset = g;
                }
            }
        }
    }

    return carr_offset;
}



// 核心函数2：计算信道抽头（信道估计）
void ofdm_chanest_vcvc_impl::get_chan_taps(const gr_complex* sync_sym1,  // 接收的第一个同步符号
                                           const gr_complex* sync_sym2,  // 接收的第二个同步符号
                                           int carr_offset,   // g
                                           std::vector<gr_complex>& taps)  // 输出信道抽头
{

    // 选择用于估计的同步符号（双符号模式用第二个，单符号模式用第一个）
    const gr_complex* sym = ((d_n_sync_syms == 2) ? sync_sym2 : sync_sym1);    // 这是输入的真实sym
    std::fill(taps.begin(), taps.end(), gr_complex(0, 0));   // 初始化taps
    
    // 根据偏移调整计算范围（避免越界，不超出0～63）
    int loop_start = 0;
    int loop_end = d_fft_len;
    if (carr_offset > 0) {
        loop_start = carr_offset;
    } else if (carr_offset < 0) {
        loop_end = d_fft_len + carr_offset;
    }
    
    // 计算信道抽头：taps[k] = 接收符号 / 参考符号（已知）
    for (int i = loop_start; i < loop_end; i++) {
        if ((d_ref_sym[i - carr_offset] != gr_complex(0, 0))) {   // 跳过保护带，i - carr_offset = 6～58
            taps[i - carr_offset] = sym[i] / d_ref_sym[i - carr_offset];    // d_ref_sym此时为第二个同步码sync_symbol2
        // 算出一个比值（真实/理论），信道估计基本都是这样，同步码其中一个作用，就是为了这里除一下
		// 这里的taps每个子载波都有一个
			if(count2<1){
				std::cout<< "284 d_ref_sym[i - carr_offset] = " << d_ref_sym[i - carr_offset] << ", i = " << i << ", carr_offset = " << carr_offset << ", sym[i] = " << sym[i] << ", taps[i - carr_offset] = " << taps[i - carr_offset] << std::endl;}

        }
    }


    // 插值（可选，单符号模式下补全非活跃子载波的抽头）
    if (d_interpolate) {

		std::cout<< "293 你没有机会来到这里 d_interpolate = " << d_interpolate << std::endl;

        for (int i = d_first_active_carrier + 1; i < d_last_active_carrier; i += 2) {
            taps[i] = taps[i - 1];
        }
        taps[d_last_active_carrier] = taps[d_last_active_carrier - 1];
    }

    // 噪声抑制（预留接口，未实现）
    if (d_eq_noise_red_len) {
		std::cout<< "303 你没有机会来到这里 d_eq_noise_red_len = " << d_eq_noise_red_len << std::endl;
        // TODO
        // 1) IFFT
        // 2) Set all elements > d_eq_noise_red_len to zero
        // 3) FFT
    }
}



// work()函数，即主函数 ，处理输入数据，输出估计结果和数据符号
// Operates on a per-frame basis
int ofdm_chanest_vcvc_impl::general_work(int noutput_items,
                                         gr_vector_int& ninput_items,
                                         gr_vector_const_void_star& input_items,
                                         gr_vector_void_star& output_items)
{
    const gr_complex* in = (const gr_complex*)input_items[0];  // 输入符号（包含同步+数据）
    gr_complex* out = (gr_complex*)output_items[0];            // 输出数据符号
    const int framesize = d_n_sync_syms + d_n_data_syms;       // 一帧大小（同步+数据）


	if(count2<1){     // 这里noutput_items就是该模块第三个参数：num of data syms
		std::cout<< "326 我来到这里 d_fft_len = " << d_fft_len << ", noutput_items = " << noutput_items << std::endl;}
    
    // 1. 估计载波偏移（使用前两个同步符号）
    int carr_offset = get_carr_offset(in, in + d_fft_len);
    
    if(count2<1){
		std::cout<< "332 我来到这里 carr_offset = " << carr_offset << ", output_items.size() = " << output_items.size() << std::endl;}
		
		
    // 2. 估计信道抽头
    std::vector<gr_complex> chan_taps(d_fft_len, 0);
    get_chan_taps(in, in + d_fft_len, carr_offset, chan_taps);


    // 3. 添加标签（传递频偏和信道抽头给后续模块）
    add_item_tag(0,
                 nitems_written(0),
                 pmt::string_to_symbol("ofdm_sync_carr_offset"),
                 pmt::from_long(carr_offset));
    add_item_tag(0,
                 nitems_written(0),
                 pmt::string_to_symbol("ofdm_sync_chan_taps"),
                 pmt::init_c32vector(d_fft_len, chan_taps));


    // 4. 复制数据符号到输出（跳过同步符号）
    if (output_items.size() == 2) {// 若有第二个输出端口，输出信道抽头

		if(count2<1){    // 因为设置output_items.size()=1  
			std::cout<< "355 应该不能到此处 output_items.size() = " << output_items.size() << std::endl;}

        gr_complex* out_chantaps = ((gr_complex*)output_items[1]);
        memcpy((void*)out_chantaps, (void*)&chan_taps[0], sizeof(gr_complex) * d_fft_len);
        produce(1, 1);
    }
    
    // 复制数据符号（从同步符号之后开始）
    memcpy((void*)out,                  // 目标地址：输出缓冲区起始位置
           (void*)&in[d_n_sync_syms * d_fft_len],  // 源地址：输入缓冲区中数据符号的起始位置
           sizeof(gr_complex) * d_fft_len * d_n_data_syms);  // 拷贝字节数：总数据符号占用的内存大小
           // sizeof(gr_complex)（通常为 8 字节）
           // 每个符号包含d_fft_len个子载波（即d_fft_len个gr_complex元素），因此 1 个符号的字节数 = sizeof(gr_complex) * d_fft_len。
           

	if(count2<1){
			std::cout<< "371 生产了码片 sizeof(gr_complex) * d_fft_len * d_n_data_syms = " << sizeof(gr_complex) * d_fft_len * d_n_data_syms << ", nitems_read(0) = " << nitems_read(0) << ", framesize = " << framesize << std::endl;}



    // 5. 传播标签（调整偏移，跳过同步符号）
    std::vector<gr::tag_t> tags;
    get_tags_in_range(tags, 0, nitems_read(0), nitems_read(0) + framesize);
    for (unsigned t = 0; t < tags.size(); t++) {
        int offset = tags[t].offset - nitems_read(0);

		if(count2<1){
			std::cout<< "382 tags.size() = " << tags.size() << ", tags[t].offset = " << tags[t].offset << ", t = " << t << ", nitems_read(0) = " << nitems_read(0) << ", offset = " << offset << ", d_n_sync_syms = " << d_n_sync_syms << std::endl;}
  
        if (offset < d_n_sync_syms) {
            offset = 0;
        } else {
            offset -= d_n_sync_syms;
        }
        tags[t].offset = offset + nitems_written(0);
        add_item_tag(0, tags[t]);

		if(count2<1){
			std::cout<< "393 消耗 framesize = " << framesize << ", tags[t].offset = " << tags[t].offset << ", t = " << t << ", nitems_read(0) = " << nitems_read(0) << ", offset = " << offset << ", d_n_sync_syms = " << d_n_sync_syms << std::endl;}

    }

    // 6. 生产输出并消耗输入
    produce(0, d_n_data_syms);
    consume_each(framesize);
    return WORK_CALLED_PRODUCE;
}

} /* namespace digital */
} /* namespace gr */
