// Per-world state of a compiled signal graph. All control time is the simulation clock.
#pragma once

#include "scene/GraphPlan.h"
#include <functional>
#include <memory>
#include "devices/Attitude.h"
#include "devices/GroundFilter.h"
#include "devices/PositionFusion.h"
#include "devices/Encoder.h"
#include "devices/Imu.h"
#include "sim/LiveSensors.h"
#include "scene/EntityChannels.h"
#include <deque>
#include <map>
#include <utility>
#include <set>


namespace ke { struct Frame; class PhysicsWorld; }

namespace ke {

struct Trace {
    struct Point {
        int64_t ns = 0;
        std::array<double, 4> values{};
    };
    int source = 0;
    int object = 0;
    std::string channel, kind;
    int64_t lastScan = -1;
    std::deque<Point> pending; // bounded bridge from simulation steps to the GUI thread
};

struct DemoImu {
    Imu sensor;
    AttitudeFilter filter;
    Quaternion pose;
    int64_t ticks = 0;

    DemoImu();
    void sample(const Vector3& rate);
};

class GraphRuntime {
public:
    using Evaluate = std::function<Value(int id, const Value& inputs, int64_t ns)>;
    void sync(const GraphPlan& doc, bool keepMeasurements = false);
    void syncTraces(const GraphPlan& doc);
    void selectFusion(int id, bool kalman);
    void setEvaluator(Evaluate fn) { evaluate_ = std::move(fn); }
    void clearResult(int id);
    Value sampled(int id, const std::string& key) const;
    const std::map<int,std::string>& errors() const { return codeErrors_; }
    bool usesGamepad() const { return !gamepads_.empty(); }
    bool active() const { return usesGamepad() || !receivers_.empty() || !lidars_.empty() || !scripts_.empty() || !encoders_.empty() || !generators_.empty() || !sources_.empty() || !sensors_.empty() || !targets_.empty() || !readers_.empty(); }
    void advance(int milliseconds);
    void step(RobotWorld& world, PhysicsWorld& physics);
    void readPositions(const SceneGraph& scene);
    const Vector3* position(int id) const;
    std::map<int, Trace>& traces() { return traces_; }
    const SensorReading* reading(int id) const;
    int encoderDirection(int id) const {
        const auto it = pins_.find(id);
        return it == pins_.end() ? 0 : it->second.direction;
    }
    ChannelValue value(int id, const std::string& key) const;
    const GroundScan* scan(int id) const;
    int filteredLidar(int id) const {
        const auto it = filters_.find(id);
        if (it == filters_.end()) return 0;
        const auto* raw = scan(it->second.lidar);
        const auto* result = scan(id);
        return raw && result && raw->sampleNs == result->sampleNs ? it->second.lidar : 0;
    }
    struct ScanPose {
        Vector3 origin{0};
        Quaternion rotation{};
        std::shared_ptr<const std::vector<Vector3>> rays;
        // Horizontal geometry travels with the samples. A 360-degree sweep omits the duplicate endpoint.
        int raysH = 0;
        double fovHDeg = 0;
    };
    const ScanPose* scanPose(int id) const {
        const auto it = scanPoses_.find(id);
        return it == scanPoses_.end() ? nullptr : &it->second;
    }
    void displayScans(const RobotWorld& world, Frame& frame) const;
    struct TrailPoint {
        Vector3 position;
        int64_t ns;
    };
    static constexpr int64_t trailDurationNs = 12'000'000'000;
    int64_t trailTimeNs() const { return trailTimeNs_; }
    const std::deque<TrailPoint>* trail(int id) const {
        const auto it = trails_.find(id);
        return it == trails_.end() ? nullptr : &it->second;
    }

protected:
    template<class K, class V>
    static V get(const std::map<K,V>& m, const K& key, V fallback = {}) {
        const auto it = m.find(key);
        return it == m.end() ? fallback : it->second;
    }
    using Source = std::pair<int,std::string>;
    struct Script {
        std::vector<std::string> outputs, returns;
        std::vector<Source> inputs;
    };
    Evaluate evaluate_;
    std::map<int,Script> scripts_;
    // Code may publish scalar controls and Position3 markers in a single evaluation.
    std::map<int,std::map<std::string, ChannelValue>> results_;
    ChannelValue readSource(const Source& s) const { return value(s.first,s.second); }
    std::map<int,std::string> codeErrors_;
    void runCode(int id, const Script& script, int64_t ns);
    struct HeadingInputs { int measured = 0, target = 0; };
    struct GainInput { Source source; GraphGain settings; };
    struct Feedback {
        std::array<Source,2> sources{};
        GraphGain settings;
        int64_t lastNs = -1;
        std::array<double,2> zero{}, previous{}, rate{};
        double update(int64_t ns, double a, double b);
    };
    std::map<int, Feedback> feedback_;
    std::map<int, int> tilts_;
    std::map<int, std::array<Source,2>> means_;
    std::vector<int> computeOrder_;
    std::map<int, HeadingInputs> headings_;
    std::map<int, GainInput> gains_;
    void compute(int64_t ns, bool running = true);
    std::set<int> gamepads_;

    std::map<std::string, Real> controls_;
    std::map<int, GraphWave> generators_;
    std::map<int, DemoImu> sources_;
    std::map<int, SensorReading> samples_;
    std::map<int, int> feeds_, sensors_, receivers_, targets_, readers_;
    std::map<int, int> encoders_;
    std::map<int,int> lidars_;
    std::map<int,int> stereoCameras_; // Device handles only. Rendering never runs on the simulation thread.
    std::map<int,BodyAttitude> attitudes_;
    std::map<int,Quaternion> rotations_;
    struct Fusion {
        int fix = 0, accel = 0, attitude = 0;
        PositionFusion filter;
    };
    std::map<int,Fusion> fusions_;
    void readFusion(const RobotWorld& world);
    struct Ground {
        int lidar = 0, imu = 0;
        Real pivotHeight = 0, tolerance = 0;
        std::vector<Vector3> rays;
    };
    std::map<int,Ground> filters_;
    std::map<int,std::shared_ptr<const GroundScan>> scans_;
    std::map<int,ScanPose> scanPoses_;
    void readScans(const RobotWorld& world);
    const std::vector<Real>* ranges(int id, const std::string& key) const;
    struct Counter {
        int source = 0, object = 0;
        QuadratureCounter decoder;
        int64_t lastNs = -1;
    };
    std::map<int, Counter> counters_;
    struct Pins { bool a, b, z; int transitions; int direction = 0; };
    std::map<int,Pins> pins_;
    void readCounters(const RobotWorld& world);
    struct Drive { int to; Source source; };
    std::map<int, Drive> drives_; // hinge scene ID -> command wire
    std::set<int> release_; // return to the scene setting after disconnect or rebind
    struct Route {
        GraphWire wire;
        std::string source;
        const EntityChannel* destination;
    };
    std::vector<Route> routes_;
    std::map<std::pair<int, std::string>, const EntityChannel*> restore_;
    struct Field {
        const EntityChannel* channel;
        ChannelValue value;
    };
    std::map<int, std::map<std::string, Field>> fields_;
    std::map<int, Vector3> positions_;
    int64_t trailTimeNs_ = 0;
    std::map<int,std::deque<TrailPoint>> trails_;
    std::map<int, Trace> traces_;
    void record(int64_t ns);
    void readPosition(const SceneGraph& scene, int id, uint32_t object);
    void advanceDevices(int milliseconds);
    void generate(int64_t ns);
    int64_t lastMs_ = 0;
};

} // namespace ke
