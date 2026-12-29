// Read-only Gazebo observer. PX4 and Iris motor plugins own all dynamics.
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo/msgs/msgs.hh>
#include <chrono>
#include <fstream>
#include <iomanip>

namespace gazebo {
class QuadObserver : public ModelPlugin {
    physics::ModelPtr model;
    std::string directory;
    double last = -1;
    transport::NodePtr node;
    transport::SubscriberPtr camera;
    event::ConnectionPtr tick;

    void image(ConstImageStampedPtr &message) {
        const auto &im = message->image();
        if (im.width()!=640 || im.height()!=480 || im.step()!=1920 || im.data().size()!=921600) return;
        std::ofstream file(directory+"/next.ppm",std::ios::binary);
        file << "P6\n640 480\n255\n";
        file.write(im.data().data(),im.data().size());
        file.close();
        if (file) std::rename((directory+"/next.ppm").c_str(),(directory+"/down.ppm").c_str());
    }

    void update(const common::UpdateInfo &info) {
        const double t = info.simTime.Double();
        if (t >= last && t-last < .01) return;
        last = t;
        const auto pose = model->WorldPose();
        const auto velocity = model->WorldLinearVel();
        const auto &rotation = pose.Rot();
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch();
        std::ofstream state(directory+"/next.pose");
        state << std::setprecision(16) << std::chrono::duration<double>(stamp).count()
              << ' ' << t << ' ' << pose.Pos().X() << ' ' << pose.Pos().Y() << ' ' << pose.Pos().Z()
              << ' ' << rotation.Yaw() << ' ' << velocity.X() << ' ' << velocity.Y()
              << ' ' << velocity.Z() << ' ' << rotation.Roll() << ' ' << rotation.Pitch();
        state.close();
        if (state) std::rename((directory+"/next.pose").c_str(),(directory+"/pose").c_str());
    }

public:
    void Load(physics::ModelPtr aircraft, sdf::ElementPtr config) override {
        model = aircraft;
        directory = config->Get<std::string>("directory");
        node.reset(new transport::Node());
        node->Init(model->GetWorld()->Name());
        camera = node->Subscribe("~/iris/base_link/down/image",&QuadObserver::image,this);
        tick = event::Events::ConnectWorldUpdateBegin(
            [this](const common::UpdateInfo &info) {update(info);});
    }
};
GZ_REGISTER_MODEL_PLUGIN(QuadObserver)
}
