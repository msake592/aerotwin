// Uses the exact gate and registration wrapper shipped in the firmware patch.
#include "CallbackGate.hpp"
#include <cassert>
#include <condition_variable>
#include <future>
#include <iostream>
#include <mutex>
#include <vector>
using namespace aerotwin_gps;
struct Barrier {
 std::mutex mutex;
 std::condition_variable cv;
 bool signalled{false};
 void set() { std::lock_guard<std::mutex> lock(mutex); signalled = true; cv.notify_all(); }
 void wait() {
  std::unique_lock<std::mutex> lock(mutex);
  assert(cv.wait_for(lock, std::chrono::seconds(10), [&] { return signalled; }));
 }
};
struct Target {
 Barrier *entered, *release;
 std::atomic<unsigned> *calls;
 void callback(const int &) { ++*calls; entered->set(); release->wait(); }
};
int main()
{
 unsigned checks = 0;
 { auto gate = std::make_shared<CallbackGate>(); gate->close(); gate->wait();
   gate->close(); gate->wait(); assert(!CallbackGate::enter(gate)); ++checks; }
 { // A retained closure may be entered after its target and owner are gone.
  auto gate = std::make_shared<CallbackGate>();
  Barrier entered, release; std::atomic<unsigned> calls{0};
  auto target = std::make_unique<Target>(Target{&entered, &release, &calls});
  auto late = guardedCallback(gate, target.get(), &Target::callback);
  std::weak_ptr<CallbackGate> weak = gate;
  gate->close(); gate->wait(); target.reset(); gate.reset();
  late(0); assert(calls == 0 && !weak.expired()); late = {}; assert(weak.expired()); ++checks;
 }
 { // Active callbacks for multiple subscriptions survive unsubscribe returning.
  auto gate = std::make_shared<CallbackGate>(); Barrier first, second, release;
  std::atomic<unsigned> calls{0};
  auto a = std::make_unique<Target>(Target{&first, &release, &calls});
  auto b = std::make_unique<Target>(Target{&second, &release, &calls});
  auto ca = guardedCallback(gate, a.get(), &Target::callback);
  auto cb = guardedCallback(gate, b.get(), &Target::callback);
  std::thread t1([&] { ca(0); }), t2([&] { cb(0); });
  first.wait(); second.wait(); gate->close(); // unsubscribe can now return
  std::atomic<bool> drained{false}; Barrier waiting;
  std::thread teardown([&] { waiting.set(); gate->wait(); drained = true; });
  waiting.wait(); assert(!drained); ca(0); cb(0); assert(calls == 2);
  release.set(); t1.join(); t2.join(); teardown.join(); assert(drained);
  a.reset(); b.reset(); ca(0); cb(0); ++checks;
 }
 { // Controlled start simultaneously permits either valid linearization order.
  for (unsigned i = 0; i < 200; ++i) {
   auto gate = std::make_shared<CallbackGate>(); Barrier start, entered, release;
   release.set(); std::atomic<unsigned> calls{0};
   auto target = std::make_unique<Target>(Target{&entered, &release, &calls});
   auto callback = guardedCallback(gate, target.get(), &Target::callback);
   std::thread t([&] { start.wait(); callback(0); });
   start.set(); gate->close(); gate->wait(); target.reset(); t.join();
   assert(calls <= 1); callback(0);
  }
  ++checks;
 }
 { // Wait holds no callback mutex; callback may acquire one before releasing.
  auto gate = std::make_shared<CallbackGate>(); std::mutex callback_mutex;
  auto lease = CallbackGate::enter(gate); assert(lease);
  std::thread finish([lease = std::move(lease), &callback_mutex]() {
   std::lock_guard<std::mutex> lock(callback_mutex);
  });
  gate->close(); gate->wait(); finish.join(); ++checks;
 }
 std::cout << "PASS: " << checks << " callback lifecycle groups (200 admission/destruction races)\n";
}
