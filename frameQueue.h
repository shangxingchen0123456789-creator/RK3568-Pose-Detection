/**
 * @file frameQueue.h
 * @brief 线程安全的有界阻塞队列 (Bounded Blocking Queue)
 *
 * 核心设计: 基于 mutex + condition_variable 的生产者-消费者模型
 *
 * 特性:
 * 1. 有界容量 - 队列满时 push 阻塞，防止内存暴涨
 * 2. 阻塞等待 - 队列空时 pop 阻塞，避免忙等浪费 CPU
 * 3. 优雅关闭 - shutdown() 唤醒所有等待线程，支持安全退出
 *
 * 在本项目中的应用:
 * - matData 队列: 解码线程(生产者) → 编码线程(消费者)，传递 BGR 帧
 * - h264data 队列: 编码线程(生产者) → 推流线程(消费者)，传递 H.264 NAL 数据
 */

#ifndef _FRAMEQUEUE_
#define _FRAMEQUEUE_
#include <iostream>
#include <thread>
#include <condition_variable>
#include <mutex>
#include <queue>
#include <vector>

template <typename T>
class frameQueue
{
public:
    /**
     * @brief 构造函数
     * @param max_data_size 队列最大容量（超过此值 push 会阻塞）
     */
    explicit frameQueue(int max_data_size) : max_size(max_data_size), shutdown_(false) {}

    /**
     * @brief 生产者接口 - 右值引用版本（零拷贝入队）
     * @param temp 待入队的数据（通过 std::move 转移所有权）
     * @return true 成功入队, false 队列已关闭
     *
     * 阻塞条件: 队列已满时阻塞，直到消费者取走数据或 shutdown
     */
    bool push(T &&temp)
    {
        std::unique_lock<std::mutex> lock(this->mtx);
        // 等待队列非满或关闭信号
        cond_not_full_.wait(lock, [this]
                            { return queue_.size() < max_size || shutdown_; });

        if (shutdown_)
            return false;

        queue_.emplace(std::move(temp));
        cond_not_empty_.notify_one();  // 通知消费者有新数据
        return true;
    }

    /**
     * @brief 生产者接口 - 左值引用版本（拷贝入队）
     */
    bool push(T &temp)
    {
        std::unique_lock<std::mutex> lock(this->mtx);
        cond_not_full_.wait(lock, [this]
                            { return queue_.size() < max_size || shutdown_; });

        if (shutdown_)
            return false;

        queue_.emplace(temp);
        cond_not_empty_.notify_one();
        return true;
    }

    /**
     * @brief 消费者接口 - 阻塞式取出队首元素
     * @param temp 输出参数，接收取出的数据
     * @return true 成功取出, false 队列已关闭且为空
     *
     * 阻塞条件: 队列为空时阻塞，直到生产者放入数据或 shutdown
     */
    bool wait_and_pop(T &temp)
    {

        std::unique_lock<std::mutex> lock(this->mtx);
        // 等待队列非空或关闭信号
        cond_not_empty_.wait(lock, [this]
                             { return !queue_.empty() || shutdown_; });

        // 关闭且队列已空时返回 false，通知消费者退出
        if (shutdown_ && queue_.empty())
            return false;

        temp = std::move(queue_.front());  // 移动语义避免拷贝
        queue_.pop();
        cond_not_full_.notify_one();  // 通知生产者有空位
        return true;
    }

    /**
     * @brief 关闭队列 - 唤醒所有阻塞的生产者和消费者
     * 调用后 push 返回 false，wait_and_pop 在队列清空后返回 false
     */
    void shutdown()
    {
        std::lock_guard<std::mutex> lock(mtx);
        shutdown_ = true;
        cond_not_empty_.notify_all();  // 唤醒所有消费者
        cond_not_full_.notify_all();   // 唤醒所有生产者
    }

    /** @brief 获取当前队列中的元素数量（线程安全） */
    size_t size() const
    {
        std::lock_guard<std::mutex> lock(mtx);
        return queue_.size();
    }

    /** @brief 清空队列中所有元素（用于重置流状态） */
    void clear()
    {
        std::lock_guard<std::mutex> lock(mtx);
        std::queue<T> tmp;
        std::swap(queue_, tmp);   // swap 技巧快速清空 queue
        cond_not_full_.notify_all();
    }

    /** @brief 判断队列是否为空（线程安全） */
    bool empty() const
    {
        std::lock_guard<std::mutex> lock(mtx);
        return queue_.empty();
    }

    /**
     * @brief 重置队列 - 清空数据并修改最大容量
     * 用于 GB28181 重新建立会话时重新初始化队列
     */
    void reset(int new_max_size)
    {
        std::lock_guard<std::mutex> lock(mtx);
        max_size = new_max_size;
        queue_ = std::queue<T>();  // 清空原有队列
        shutdown_ = false;         // 重新启动队列
        cond_not_empty_.notify_all();
    }

private:
    mutable std::mutex mtx;                 // 互斥锁 (mutable 允许 const 成员函数加锁)
    std::condition_variable cond_not_empty_; // 条件变量: 队列非空时通知消费者
    std::condition_variable cond_not_full_;  // 条件变量: 队列非满时通知生产者
    size_t max_size;                         // 队列最大容量
    bool shutdown_;                          // 关闭标志
    std::queue<T> queue_;                    // 底层 STL 队列
};
#endif // _FRAMEQUEUE_