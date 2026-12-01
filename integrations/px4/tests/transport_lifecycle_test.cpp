// Installed Transport subscription/closure and active-after-unsubscribe check.
#include "CallbackGate.hpp"
#include <gz/transport.hh>
#include <gz/msgs/int32.pb.h>
#include <cassert>
#include <future>
#include <iostream>
using namespace aerotwin_gps;
struct Target {
 std::promise<void> entered;
 std::shared_future<void> release;
 void callback(const gz::msgs::Int32 &) { entered.set_value(); release.wait(); }
};
int main()
{
 auto gate = std::make_shared<CallbackGate>();
 std::promise<void> release;
 auto target = std::make_unique<Target>(); target->release = release.get_future().share();
 auto entered = target->entered.get_future();
 auto closure = guardedCallback(gate, target.get(), &Target::callback);
 gz::msgs::Int32 msg; msg.set_data(7);
 {
 gz::transport::Node node;
 assert(node.Subscribe("/f4/lifetime", closure));
 auto publisher = node.Advertise<gz::msgs::Int32>("/f4/lifetime"); assert(publisher.Valid());
 assert(publisher.Publish(msg));
 assert(entered.wait_for(std::chrono::seconds(10)) == std::future_status::ready);
 gate->close();
 assert(node.Unsubscribe("/f4/lifetime"));
 // The actual installed handler is still inside the admitted callback here.
 closure(msg); // closed admission must reject without invoking Target again
 release.set_value(); gate->wait(); target.reset();
 closure(msg); // retained closure after actual unsubscribe and target destruction
 } // actual Node destroyed; closure still independently owns gate
 closure(msg);
 std::cout << "PASS: installed Transport active completion and retained late closure\n";
}
