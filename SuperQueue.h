#ifndef SUPER_QUEUE_H
#define SUPER_QUEUE_H

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>
#include <type_traits>
#include <utility>

// 定义缓存行大小
#if defined(__cpp_lib_hardware_interference_size)
// C++17及以上支持的标准缓存行大小（硬件破坏性干扰大小）
constexpr std::size_t CACHE_LINE_SIZE = std::hardware_destructive_interference_size;
#else
// 不支持时默认64字节（现代CPU缓存行通常为64字节）
constexpr size_t CACHE_LINE_SIZE = 64;
#endif

// 退避策略类：用于CAS操作失败时的重试延迟，减少CPU资源浪费
class BackOff{
public:
    void pause(){
        // 每次失败后，暂停次数翻倍（指数退避），减少冲突
        for(int i=0;i<_count;i++){
            cpu_pause();    // CPU暂停指令，减少忙等待
        }
        // 限制最大退避次数，避免过度延迟
        if(_count < 1024){
            _count *= 2;
        }
    }

    [[maybe_unused]] void reset(){
        _count *=2;
    }

private:
    static void cpu_pause(){
// x86架构：使用pause指令，减少CAS重试时的缓存冲突
#if defined(__x86_64__) || defined(__i386__) 
     __builtin_ia32_pause();// GCC内置函数，对应x86的PAUSE指令
// ARM架构：使用yield指令，提示处理器当前线程处于等待状态
#elif defined(__arm__) || defined(__aarch64__) 
    __asm__ __volatile__("yield" ::: "memory");// ARM的YIELD指令
// 其他架构：使用线程yield
#else 
    std::this_thread::yield();// 让出CPU时间片，允许其他线程运行
#endif    
    }

    int _count = 1; // 退避计数器，初始为1

};


// 无锁队列类
template<typename T,size_t Capacity>
class SuperQueue{
private:
    // 静态断言：确保容量为2的幂(便于用位运算替代取模，提升性能)
    static_assert((Capacity & (Capacity - 1)) == 0,"Capacity must be a power of 2");
    // 静态断言：元素必须是可移动或可复制（队列需要转移元素所有权）
    static_assert(std::is_nothrow_move_constructible_v<T> || std::is_nothrow_copy_constructible_v<T>,"T must be move or copy constructible");
    // 静态断言：移动或复制操作不能抛异常（无锁操作需保证异常安全）
    static_assert(std::is_nothrow_move_constructible_v<T> || std::is_nothrow_copy_constructible_v<T>,"the copy or move shouldn't throw error");

    // 缓存行大小
    static constexpr size_t CACHE_LINE_SIZE = 64;

    // 队列中的单个槽位：存储元素喝状态信息
    // alignas(CACHE_LINE_SIZE)：确保每个槽位独占一个缓存行，避免伪共享
    struct alignas(CACHE_LINE_SIZE) Slot{
        std::atomic<size_t> _sequence{0}; // 序列号，用于判断槽位状态（空闲/已填充/已消费）
        // 存储元素的原始内存（按T类型对齐，避免内存对齐问题）
        alignas(T) std::array<std::byte, sizeof(T)> _storage;
        // 获取存储的元素指针（通过std::launder解决类型别名问题）
        T *data() noexcept
        {
            return std::launder(reinterpret_cast<T *>(_storage.data()));
        }
    };

    // 入队位置：原子变量，记录下一个待插入元素的位置
    // alignas(CACHE_LINE_SIZE)：与出队位置分离到不同缓存行，避免伪共享
    alignas(CACHE_LINE_SIZE) std::atomic<size_t> _enqueue_pos{0};
    // 出队位置：原子变量，记录下一个待取出元素的位置
    alignas(CACHE_LINE_SIZE) std::atomic<size_t> _dequeue_pos{0};

    // 环形缓冲区：存储元素的槽位数组
    std::array<Slot, Capacity> _buffer;

public:
    // 构造函数：初始化每个槽位的序列号
    SuperQueue() {
        // 初始时，每个槽位的序列号等于其索引（表示"空闲可写入"）
        for(int i=0;i<Capacity;++i){
            // memory_order_relaxed：初始化无需同步，仅当前线程可见
            _buffer[i]._sequence.store(i, std::memory_order_relaxed);
        }
    }

    // 析构函数：销毁队列中剩余的元素
    ~SuperQueue(){
        // 加载当前入队和出队位置（relaxed：仅需当前线程可见）
        size_t front = _dequeue_pos.load(std::memory_order_relaxed);
        size_t back = _enqueue_pos.load(std::memory_order_relaxed);

        // 遍历所有已入队但未出队的元素，销毁它们
        while(front != back){
            // 计算槽位索引（位运算替代取模：front & (Capacity-1) 等价于 front % Capacity）
            size_t pos = front & (Capacity - 1);
            // 检查序列号：若为front+1，表示元素已构造完成
            if (_buffer[pos]._sequence.load(std::memory_order_acquire) == front + 1)
            {
                std::destroy_at(_buffer[pos].data());  // 销毁元素
            }
            ++front;
        }
    }

    // 插入元素（原地构造，支持完美转发）
    template <typename... Args>
    bool emplace(Args &&...args){
        Slot *slot;     // 指向待插入元素的槽位
        // 加载当前入队位置（relaxed：初始读取无需同步）
        size_t pos = _enqueue_pos.load(std::memory_order_relaxed);
        BackOff backoff;   // 退避策略实例

        while(true){    // 循环直到成功插入或确定队列满
            slot = &_buffer[pos & (Capacity - 1)];
            size_t seq = slot->_sequence.load(std::memory_order_acquire);
            // 计算序列号与当前位置的差值（判断槽位状态）
            intptr_t diff = (intptr_t)seq - (intptr_t)pos;

            if(diff == 0){
                // 差值为0：槽位空闲，尝试占用（CAS操作）
                // 若_enqueue_pos当前值仍为pos，则更新为pos+1，返回true
                if(_enqueue_pos.compare_exchange_weak(pos,pos+1,std::memory_order_relaxed)){
                    break;  // 成功获取槽位，退出循环
                }
                else{
                    backoff.pause();    // CAS失败，退避后重试
                }
            }
            else if(diff < 0){
                // 差值为负：槽位被其他生产者占用且队列已满（无法插入）
                return false;
            }
            else{
                // 差值为正：槽位已被其他生产者处理，重新加载入队位置
                pos = _enqueue_pos.load(std::memory_order_relaxed);
                backoff.pause();    // 退避后重试
            }
        }

        // 在槽位中构造元素（完美转发参数，原地构造）
        std::construct_at(slot->data(),std::forward<Args>(args)...);

        // 更新序列号为pos+1（表示"已填充元素，可出队"）
        // release：确保元素构造的结果对其他线程可见
        slot->_sequence.store(pos + 1, std::memory_order_release);

        return true;  // 插入成功
    }


    // 取出元素（存储到result中）
    bool pop(T& result){
        Slot *slot;     // 指向当前操作的槽位
        // 加载当前出队位置（relaxed：初始读取无需同步）
        size_t pos = _dequeue_pos.load(std::memory_order_relaxed);
        BackOff backoff;    // 退避策略实例

        while(true){    // 循环直到成功取出或确定队列空
            // 计算槽位索引（位运算取模）
            slot = &_buffer[pos & (Capacity-1)];
            // 加载槽位的序列号（acquire：确保能看到元素的构造结果）
            size_t seq = slot->_sequence.load(std::memory_order_acquire);
            // 计算序列号与当前位置+1的差值（判断槽位状态）
            intptr_t diff = (intptr_t)seq - (intptr_t)(pos+1);

            if (diff == 0)
            {
            // 差值为0：槽位有可出队元素，尝试占用（CAS操作）
            // 若_dequeue_pos当前值仍为pos，则更新为pos+1，返回true
            if (_dequeue_pos.compare_exchange_weak(pos, pos + 1,std::memory_order_relaxed))  // 成功时无需同步（后续release会保证）))
            {
                break;  // 成功获取槽位，退出循环
            }
                backoff.pause();  // CAS失败，退避后重试
            }
            else if (diff < 0)
            {
                // 差值为负：槽位无元素（队列空）
                return false;
            }
            else
            {
                // 差值为正：槽位已被其他消费者处理，重新加载出队位置
                pos = _dequeue_pos.load(std::memory_order_relaxed);
                backoff.pause();  // 退避后重试
            }
        }

        // 取出元素（移动语义，避免拷贝）
        result = std::move(*slot->data());
        std::destroy_at(slot->data());  // 销毁原位置的元素

        // 更新序列号为pos + Capacity（表示"已消费，可重新入队"）
        // release：确保元素销毁和序列号更新对生产者可见
        slot->_sequence.store(pos + Capacity, std::memory_order_release);

        return true;  // 取出成功

    }

  // 获取当前队列大小（元素数量）
  [[nodiscard]] size_t size() const noexcept
  {
    // 加载入队和出队位置（relaxed：大小计算无需严格同步）
    size_t head = _enqueue_pos.load(std::memory_order_relaxed);
    size_t tail = _dequeue_pos.load(std::memory_order_relaxed);
    return head - tail;  // 差值即为元素数量
  }


  // 检查队列是否为空
  [[nodiscard]] bool empty() const noexcept
  {
    return size() == 0;
  }


};






#endif // SUPER_QUEUE_H