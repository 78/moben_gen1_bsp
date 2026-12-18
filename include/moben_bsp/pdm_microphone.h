#ifndef _PDM_MICROPHONE_H
#define _PDM_MICROPHONE_H

#include <stdint.h>
#include <stddef.h>
#include <mutex>
#include "driver/i2s_pdm.h"
#include "driver/gpio.h"

// PDM 麦克风类 (单例模式)
class PdmMicrophone {
public:
    // 声道选择枚举
    enum class Channel {
        kLeft,   // 左声道
        kRight,  // 右声道
    };

    // 获取单例实例
    static PdmMicrophone& GetInstance();
    
    // 设置声道 (可在运行时动态切换)
    // @return: 成功返回 true，失败返回 false
    bool SetChannel(Channel channel);
    
    // 获取当前声道设置
    Channel GetChannel() const { return channel_; }
    
    // 初始化麦克风
    bool Init();
    
    // 启动麦克风
    bool Start();
    
    // 停止麦克风
    bool Stop();
    
    // 读取音频数据
    // @param buffer: 输出缓冲区
    // @param samples: 期望读取的样本数
    // @param timeout_ms: 超时时间（毫秒）
    // @return: 实际读取的样本数，失败返回 -1
    int Read(int16_t* buffer, size_t samples, uint32_t timeout_ms = 1000);
    
    // 获取音频统计信息
    struct AudioStats {
        int samples;
        float avg;
        float rms;
        int16_t min_val;
        int16_t max_val;
        int peak_to_peak;
    };
    
    // 计算音频统计信息
    AudioStats CalculateStats(const int16_t* buffer, size_t samples);
    
    // 获取采样率
    uint32_t GetSampleRate() const { return sample_rate_; }
    
    // 检查麦克风是否已初始化
    bool IsInitialized() const { return rx_handle_ != nullptr; }
    
    // 检查麦克风是否正在运行
    bool IsRunning() const { return is_running_; }

private:
    // 私有构造函数 (单例模式)
    PdmMicrophone();
    
    // 析构函数
    ~PdmMicrophone();
    
    // GPIO 配置 (从 config.h 获取)
    gpio_num_t clk_gpio_;
    gpio_num_t din_gpio_;
    
    // 采样率 (从 config.h 获取)
    uint32_t sample_rate_;
    
    // I2S 通道句柄
    i2s_chan_handle_t rx_handle_;
    
    // 运行状态
    bool is_running_;
    
    // 声道选择
    Channel channel_;
    
    // 互斥锁 (保护 I2S 操作)
    mutable std::mutex mutex_;

    // 禁用拷贝构造和赋值
    PdmMicrophone(const PdmMicrophone&) = delete;
    PdmMicrophone& operator=(const PdmMicrophone&) = delete;
};

#endif // _PDM_MICROPHONE_H
