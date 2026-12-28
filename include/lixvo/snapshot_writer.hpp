#pragma once
#include "slam.hpp"
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>

namespace lixvo {
class SnapshotWriter {
  struct Request {
    std::string path;
    std::shared_ptr<const Snapshot> snapshot;
  };
  std::deque<Request> queue;
  std::mutex mutex;
  std::condition_variable ready;
  bool stop = false;
  std::function<void(const std::string &, const std::string &)> report;
  std::thread worker;
  void run() {
    for (;;) {
      Request request;
      {
        std::unique_lock<std::mutex> lock(mutex);
        ready.wait(lock, [&] { return stop || !queue.empty(); });
        if (queue.empty())
          return;
        request = std::move(queue.front());
        queue.pop_front();
        ready.notify_all();
      }
      try {
        request.snapshot->save(request.path);
        report(request.path, "");
      } catch (const std::exception &e) {
        report(request.path, e.what());
      }
    }
  }

public:
  explicit SnapshotWriter(std::function<void(const std::string &, const std::string &)> done)
      : report(std::move(done)), worker([this] { run(); }) {}
  ~SnapshotWriter() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      stop = true;
      ready.notify_all();
    }
    worker.join();
  }
  // Called only by the graph owner. The executor never waits for disk I/O.
  bool submit(const std::string &path, const Snapshot &snapshot, bool drain = false) {
    std::unique_lock<std::mutex> lock(mutex);
    if (drain)
      ready.wait(lock, [&] { return queue.size() < 2; });
    if (queue.size() >= 2)
      return false;
    lock.unlock();
    auto copy = std::make_shared<const Snapshot>(snapshot);
    lock.lock();
    queue.push_back({path, std::move(copy)});
    ready.notify_one();
    return true;
  }
};
} // namespace lixvo
