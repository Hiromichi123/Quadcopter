// Gazebo-only moving deck and soft parcel fixture. The aircraft is never repositioned.
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <cmath>
#include <iomanip>
#include <fstream>
#include <cstdio>

namespace gazebo {
class CircuitFixture : public ModelPlugin {
    physics::ModelPtr cart, parcel, iris;
    event::ConnectionPtr tick;
    std::string dir;
    double start=-1, speed=0, initial=0, last=-1;
    bool released=false;
    std::ofstream trace;
    event::ConnectionPtr traceTick;
    void observe() {
        if (!iris || !trace) return;
        auto world=cart->GetWorld();
        auto manager=world->Physics()->GetContactManager();
        int points=0;
        double depth=0, force=0;
        for (unsigned i=0; i<manager->GetContactCount(); ++i) {
            const auto *c=manager->GetContact(i);
            if (!c || !c->collision1 || !c->collision2) continue;
            auto a=c->collision1->GetModel(), b=c->collision2->GetModel();
            if (!((a==iris && b==cart) || (b==iris && a==cart))) continue;
            for (int j=0; j<c->count; ++j) {
                ++points;
                depth=std::max(depth,c->depths[j]);
                const auto &w=c->wrench[j];
                force+=(a==iris?w.body1Force:w.body2Force).Z();
            }
        }
        auto v=iris->WorldLinearVel();
        trace<<world->SimTime().Double()<<','<<points<<','<<depth<<','<<force
             <<','<<iris->WorldPose().Pos().Z()<<','<<v.Z()
             <<','<<cart->WorldLinearVel().Length()<<'\n';
        if (world->Iterations()%50==0) trace.flush();
    }
    void update(const common::UpdateInfo &info) {
        const double t=info.simTime.Double();
        if (!iris) iris=cart->GetWorld()->ModelByName("iris");
        if (!parcel) parcel=cart->GetWorld()->ModelByName("soft_parcel");
        if (!iris || !parcel) return;
        if (start < 0 && t-last>=.02) {
            double v,first;
            if ((std::ifstream(dir+"/lap") >> v >> first) && v>=.09 && v<=.25 && first>=.05 && first<=.25) {
                speed=v; initial=first;
                start=t;
            }
        }
        constexpr double R=.75, arc=M_PI*R, length=3+2*arc;
        const double elapsed=start<0?0:t-start;
        // Optional change of speed after the first gate, ramped over two seconds.
        double after=initial>0?std::max(0.,elapsed-1.5/initial):0;
        double ramp=std::min(2.,after);
        double d=std::min(length,elapsed*initial+(speed-initial)*(ramp*ramp/4+after-ramp));
        const double v=d>=length?0:initial+(speed-initial)*ramp/2;
        // The front edge crosses A, the deck centre trails it by 30 cm.
        double s=d-.3,x=1.5,y=2+s,a=0,w=0;
        if (s>=1.5 && s<1.5+arc) {
            a=(s-1.5)/R; x=2.25-R*cos(a); y=3.5+R*sin(a); w=-v/R;
        } else if(s>=1.5+arc && s<3+arc) {
            x=3.; y=3.5-(s-1.5-arc); a=M_PI;
        } else if(s>=3+arc) {
            a=M_PI+(s-3-arc)/R; x=2.25-R*cos(a); y=2+R*sin(a); w=-v/R;
        }
        const double vx=v*sin(a),vy=v*cos(a);
        cart->SetWorldPose({x,y,0,0,0,-a});
        cart->SetLinearVel({vx,vy,0});
        cart->SetAngularVel({0,0,w});
        if(t-last<.019) return;
        last=t;
        if (!released && start>=0 && std::ifstream(dir+"/parcel")) {
            released=true;
            auto p=iris->WorldPose().Pos();
            parcel->SetWorldPose({p.X(),p.Y(),p.Z()-.128,0,0,0});
            parcel->SetLinearVel(iris->WorldLinearVel());
            parcel->GetLink("foam")->SetGravityMode(true);
        }
        auto p=parcel->WorldPose().Pos();
        std::ofstream out(dir+"/deck.tmp");
        out<<std::setprecision(12)<<t<<' '<<elapsed<<' '<<d<<' '<<x<<' '<<y<<' '<<vx<<' '<<vy
           <<' '<<M_PI/2-a<<' '<<w<<' '<<released<<' '<<p.X()<<' '<<p.Y()<<' '<<p.Z()<<'\n';
        out.close();
        if(out) std::rename((dir+"/deck.tmp").c_str(),(dir+"/deck").c_str());
    }
public:
    void Load(physics::ModelPtr model, sdf::ElementPtr cfg) override {
        cart=model;
        dir=cfg->Get<std::string>("directory");
        if (cfg->HasElement("trace") && cfg->Get<bool>("trace")) {
            // Only enabled in a disposable diagnostic world. Gazebo normally
            // drops contacts for collisions without a contact subscriber.
            cart->GetWorld()->Physics()->GetContactManager()->SetNeverDropContacts(true);
            trace.open(dir+"/deck-contact.csv");
            trace<<std::setprecision(12)<<"t,points,depth_m,force_z_N,z_m,vz_mps,cart_mps\n";
            traceTick=event::Events::ConnectWorldUpdateEnd([this](){observe();});
        }
        tick=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &i){update(i);});
    }
};
GZ_REGISTER_MODEL_PLUGIN(CircuitFixture)
}
