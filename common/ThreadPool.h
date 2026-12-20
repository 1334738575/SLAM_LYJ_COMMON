#ifndef SLAM_LYJ_THREADPOOL_H
#define SLAM_LYJ_THREADPOOL_H

#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

#include "base/Base.h"

namespace COMMON_LYJ
{

    using Task = std::function<void()>;
    using TaskFor = std::function<void(uint64_t, uint64_t)>;
    using TaskForWithId = std::function<void(uint64_t, uint64_t, uint32_t)>;

    class SLAM_LYJ_API Thread : public std::thread
    {
    private:
        /* data */
        int m_id = -1;

        std::queue<Task>* m_tasks = nullptr;
        std::condition_variable* m_taskCon = nullptr;
        std::condition_variable* m_doneCon = nullptr;
        std::mutex* m_mtx = nullptr;
        bool* m_stopping = nullptr;
        int* m_activeTasks = nullptr;
        std::thread m_worker;
    public:
        Thread(/* args */) = delete;

        Thread(std::queue<Task>* _tasks,
            std::condition_variable* _taskCon,
            std::condition_variable* _doneCon,
            std::mutex* _mtx,
            bool* _stopping,
            int* _activeTasks,
            const int _id);
        ~Thread();

        void start();
        int getIdInner();
        void join();
    };




    class SLAM_LYJ_API ThreadPool
    {
    private:
        /* data */
        std::condition_variable m_con;
        std::condition_variable m_doneCon;
        std::mutex m_mtx;
        std::queue<Task> m_tasks;
        int m_threadNum = -1;
        int m_maxThreadNum = -1;
        int m_activeTasks = 0;
        bool m_stopping = false;
        std::vector<Thread*> m_thds;
    public:
        ThreadPool(/* args */) = delete;
        ThreadPool(const int _threadNum);
        ~ThreadPool();

        // void start();
        void addTask(Task _task);
        void finish();
        int maxThreadNum();
        int currentThreadNum();

        void process(TaskFor _task, uint64_t _s, uint64_t _e);
        void processWithId(TaskForWithId _task, uint64_t _s, uint64_t _e);
    };




}

#endif //SLAM_LYJ_THREADPOOL_H

