#include "ThreadPool.h"

#include <algorithm>
#include <exception>
#include <iostream>

namespace COMMON_LYJ
{
    Thread::Thread(std::queue<Task>* _tasks,
        std::condition_variable* _taskCon,
        std::condition_variable* _doneCon,
        std::mutex* _mtx,
        bool* _stopping,
        int* _activeTasks,
        const int _id)
        : m_id(_id),
        m_worker(&Thread::start, this),
        m_tasks(_tasks),
        m_taskCon(_taskCon),
        m_doneCon(_doneCon),
        m_mtx(_mtx),
        m_stopping(_stopping),
        m_activeTasks(_activeTasks)
    {
#ifdef SYS_DEBUG
        std::cout << "start thread: " << _id << std::endl;
#endif
    }

    Thread::~Thread()
    {
    }

    void Thread::start()
    {
        while (true)
        {
            Task func;
            {
                std::unique_lock<std::mutex> lck(*m_mtx);
                m_taskCon->wait(lck, [&] { return *m_stopping || !m_tasks->empty(); });
                if (*m_stopping && m_tasks->empty()) {
                    break;
                }
                func = std::move(m_tasks->front());
                m_tasks->pop();
                ++(*m_activeTasks);
            }

            try {
                func();
            }
            catch (const std::exception& e) {
                std::cerr << "[thread-pool] worker " << m_id << " task exception: " << e.what() << std::endl;
            }
            catch (...) {
                std::cerr << "[thread-pool] worker " << m_id << " task unknown exception" << std::endl;
            }

            {
                std::lock_guard<std::mutex> lck(*m_mtx);
                --(*m_activeTasks);
                if (m_tasks->empty() && *m_activeTasks == 0) {
                    m_doneCon->notify_all();
                }
            }
        }
    }

    void Thread::join()
    {
        if (m_worker.joinable()) {
            m_worker.join();
        }
    }

    int Thread::getIdInner()
    {
        return m_id;
    }

    ThreadPool::ThreadPool(const int _threadNum)
    {
        m_maxThreadNum = static_cast<int>(std::thread::hardware_concurrency());
        if (m_maxThreadNum <= 0) {
            m_maxThreadNum = 1;
        }
        if (_threadNum <= 0 || _threadNum > m_maxThreadNum - 3)
            m_threadNum = std::max(1, m_maxThreadNum - 3);
        else
            m_threadNum = _threadNum;
#ifdef SYS_DEBUG
        std::cout << "create thread pool, size: " << m_threadNum << std::endl;
#endif
        m_thds.resize(m_threadNum, nullptr);
        for (int i = 0; i < m_threadNum; ++i) {
            m_thds[i] = new Thread(&m_tasks, &m_con, &m_doneCon, &m_mtx, &m_stopping, &m_activeTasks, i);
        }
    }

    ThreadPool::~ThreadPool()
    {
        {
            std::lock_guard<std::mutex> lck(m_mtx);
            m_stopping = true;
        }
        m_con.notify_all();

        for (int i = 0; i < m_threadNum; ++i)
        {
            if (m_thds[i]) {
                m_thds[i]->join();
                delete m_thds[i];
            }
#ifdef SYS_DEBUG
            std::cout << "delete thread:" << i << std::endl;
#endif
        }
    }

    void ThreadPool::addTask(Task _task)
    {
        {
            std::lock_guard<std::mutex> lck(m_mtx);
            m_tasks.push(std::move(_task));
        }
        m_con.notify_one();
    }

    void ThreadPool::finish()
    {
        std::unique_lock<std::mutex> lck(m_mtx);
        m_doneCon.wait(lck, [&] { return m_tasks.empty() && m_activeTasks == 0; });
    }

    int ThreadPool::maxThreadNum()
    {
        return m_maxThreadNum;
    }

    int ThreadPool::currentThreadNum()
    {
        return m_threadNum;
    }

    void ThreadPool::process(TaskFor _task, uint64_t _s, uint64_t _e)
    {
        if (_s >= _e) {
            return;
        }
        if (m_threadNum <= 1)
        {
            _task(_s, _e);
            return;
        }

        const uint64_t total = _e - _s;
        const int task_count = static_cast<int>(std::min<uint64_t>(static_cast<uint64_t>(m_threadNum), total));
        const uint64_t block = total / task_count;
        uint64_t remain = total % task_count;
        uint64_t start = _s;

        for (int i = 0; i < task_count; ++i)
        {
            uint64_t end = start + block;
            if (remain > 0) {
                ++end;
                --remain;
            }
            auto func = [_task, start, end]() {
                _task(start, end);
                };
            addTask(func);
            start = end;
        }
        finish();
    }

    void ThreadPool::processWithId(TaskForWithId _task, uint64_t _s, uint64_t _e)
    {
        if (_s >= _e) {
            return;
        }
        if (m_threadNum <= 1)
        {
            _task(_s, _e, 0);
            return;
        }

        const uint64_t total = _e - _s;
        const int task_count = static_cast<int>(std::min<uint64_t>(static_cast<uint64_t>(m_threadNum), total));
        const uint64_t block = total / task_count;
        uint64_t remain = total % task_count;
        uint64_t start = _s;

        for (int i = 0; i < task_count; ++i)
        {
            uint64_t end = start + block;
            if (remain > 0) {
                ++end;
                --remain;
            }
            auto func = [_task, start, end, i]() {
                _task(start, end, static_cast<uint32_t>(i));
                };
            addTask(func);
            start = end;
        }
        finish();
    }
}
