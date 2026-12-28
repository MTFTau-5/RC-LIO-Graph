#include "lixvo/async_optimizer.hpp"
#include "lixvo/local_optimizer.hpp"
#include <condition_variable>
#include <mutex>
#include <thread>

namespace lixvo {
struct AsyncOptimizer::Impl {
  struct Job {
    uint64_t session;
    State seed;
    Pose lio;
    Mat6 noise;
    Time received;
    std::deque<Imu> samples;
  };
  std::function<Time()> clock;
  std::deque<Imu> samples;
  std::deque<Job> jobs;
  std::deque<Result> results;
  std::mutex mutex;
  std::condition_variable ready;
  uint64_t generation = 1;
  size_t drops = 0;
  bool stop = false;
  std::thread worker;

  explicit Impl(std::function<Time()> now) : clock(std::move(now)), worker([this] { run(); }) {}
  ~Impl() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      stop = true;
      ready.notify_one();
    }
    worker.join();
  }
  void clear() {
    ++generation;
    drops += jobs.size() + results.size();
    jobs.clear();
    results.clear();
    ready.notify_one();
  }
  void run() {
    uint64_t active = 0;
    std::optional<LocalOptimizer> solver;
    for (;;) {
      Job job;
      {
        std::unique_lock<std::mutex> lock(mutex);
        ready.wait(lock, [&] { return stop || active != generation || !jobs.empty(); });
        if (stop)
          return;
        if (active != generation) {
          active = generation;
          lock.unlock();
          solver.reset();
          continue;
        }
        job = std::move(jobs.front());
        jobs.pop_front();
      }
      std::optional<State> solution;
      try {
        if (!solver)
          solver.emplace();
        for (const auto &sample : job.samples)
          solver->addImu(sample);
        if (!solver->update(job.seed.t, job.seed, job.lio, job.noise, &solution.emplace()))
          solution.reset();
      } catch (const std::exception &) {
        // An interrupted solve can leave a partially modified graph.
        solution.reset();
      }
      if (!solution)
        solver.reset();
      const Time completed = clock();
      std::lock_guard<std::mutex> lock(mutex);
      if (active != generation) {
        ++drops;
        continue;
      }
      if (results.size() == 8) {
        results.pop_front();
        ++drops;
      }
      results.push_back({active, job.seed.t, completed, job.seed.pose, std::move(solution), job.received});
    }
  }
};
AsyncOptimizer::AsyncOptimizer(std::function<Time()> clock) : impl(new Impl(std::move(clock))) {}
AsyncOptimizer::~AsyncOptimizer() = default;
// samples is owned by the single ROS executor until handed to the worker.
void AsyncOptimizer::addImu(const Imu &sample) {
  auto &samples = impl->samples;
  samples.push_back(sample);
  while (samples.size() > 4096 || sample.t - samples.front().t > 3 * second)
    samples.pop_front();
}
void AsyncOptimizer::submit(const State &seed, const Pose &lio, const Mat6 &noise, Time received) {
  auto &q = *impl;
  std::lock_guard<std::mutex> lock(q.mutex);
  if (q.jobs.size() == 4)
    q.clear();
  q.jobs.push_back({q.generation, seed, lio, noise, received, {}});
  auto &batch = q.jobs.back().samples;
  batch.swap(q.samples);
  // Keep a bracket for delayed LIO and for a fresh anchor after a reset.
  auto it = std::lower_bound(batch.begin(), batch.end(), seed.t,
                             [](const Imu &m, Time t) { return m.t < t; });
  if (it != batch.begin())
    --it;
  q.samples.assign(it, batch.end());
  q.ready.notify_one();
}
void AsyncOptimizer::reset() {
  std::lock_guard<std::mutex> lock(impl->mutex);
  impl->clear();
  impl->samples.clear();
}
std::deque<AsyncOptimizer::Result> AsyncOptimizer::take() {
  std::lock_guard<std::mutex> lock(impl->mutex);
  std::deque<Result> results;
  results.swap(impl->results);
  return results;
}
size_t AsyncOptimizer::depth() const {
  std::lock_guard<std::mutex> lock(impl->mutex);
  return impl->jobs.size();
}
size_t AsyncOptimizer::dropped() const {
  std::lock_guard<std::mutex> lock(impl->mutex);
  return impl->drops;
}
uint64_t AsyncOptimizer::session() const {
  std::lock_guard<std::mutex> lock(impl->mutex);
  return impl->generation;
}
} // namespace lixvo
