// Gazebo Classic transport client. Stdout carries one JSON event per line.
#include <gazebo/gazebo_client.hh>
#include <gazebo/common/Image.hh>
#include <gazebo/common/HeightmapData.hh>
#include <gazebo/common/Mesh.hh>
#include <gazebo/common/Material.hh>
#include <gazebo/common/MeshManager.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo/msgs/msgs.hh>
#include <google/protobuf/util/json_util.h>
#include <json/json.h>
#include <jpeglib.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <vector>
#include <sstream>

using namespace gazebo;
using Clock = std::chrono::steady_clock;
static std::mutex outputMutex;
static std::string imagePath;
static std::atomic<int> quality{80};
static std::atomic<int> fps{12};
static std::atomic<bool> dirty{true}, worldReady{false};

static void writeEvent(const std::string &line) {
    std::lock_guard<std::mutex> lock(outputMutex);
    std::cout << line << std::endl;
}

static void send(const Json::Value &event) {
    Json::StreamWriterBuilder writer;
    writer["indentation"] = "";
    writeEvent(Json::writeString(writer, event));
}

static void onPoses(ConstPosesStampedPtr &batch) {
    static Clock::time_point last;
    auto now = Clock::now();
    if (now - last < std::chrono::milliseconds(12)) return;
    last = now;
    std::ostringstream out;
    out.precision(10);
    out << "{\"poses\":[";
    bool first = true;
    for (const auto &pose : batch->pose()) {
        if (!pose.has_id()) continue;
        const auto &p = pose.position();
        const auto &q = pose.orientation();
        if (!first) out << ',';
        first = false;
        out << '[' << pose.id() << ',' << p.x() << ',' << p.y() << ',' << p.z()
            << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << ']';
    }
    out << "]}";
    writeEvent(out.str());
}

static void onStats(ConstWorldStatisticsPtr &stats) {
    worldReady = true;
    Json::Value info;
    info["stats"]["paused"] = stats->paused();
    info["stats"]["time"] = stats->sim_time().sec() + stats->sim_time().nsec() * 1e-9;
    info["stats"]["real"] = stats->real_time().sec() + stats->real_time().nsec() * 1e-9;
    static int count = -1;
    if (count != stats->model_count()) {
        count = stats->model_count();
        dirty = true;
    }
    send(info);
}

static void onModel(ConstModelPtr &) { dirty = true; }

// Encode the sensor's own pixels, independent of the browser's orbit camera.
static void saveImage(const msgs::Image &image) {
    static Clock::time_point last;
    const auto now = Clock::now();
    const auto interval = std::chrono::microseconds(1000000 / fps.load());
    if (now < last) return;
    last = std::max(last + interval, now + interval / 2);
    J_COLOR_SPACE color;
    int channels;
    switch (image.pixel_format()) {
        case common::Image::L_INT8: color = JCS_GRAYSCALE; channels = 1; break;
        case common::Image::RGB_INT8: color = JCS_RGB; channels = 3; break;
        case common::Image::BGR_INT8: color = JCS_EXT_BGR; channels = 3; break;
        case common::Image::RGBA_INT8: color = JCS_EXT_RGBA; channels = 4; break;
        case common::Image::BGRA_INT8: color = JCS_EXT_BGRA; channels = 4; break;
        default: return;
    }
    if (!image.width() || !image.height() || image.width() > JPEG_MAX_DIMENSION ||
        image.height() > JPEG_MAX_DIMENSION || image.step() < image.width() * channels ||
        image.data().size() < size_t(image.step()) * image.height()) return;
    const auto temp = imagePath + ".part";
    FILE *file = fopen(temp.c_str(), "wb");
    if (!file) return;
    jpeg_compress_struct encoder{};
    jpeg_error_mgr errors;
    encoder.err = jpeg_std_error(&errors);
    jpeg_create_compress(&encoder);
    jpeg_stdio_dest(&encoder, file);
    encoder.image_width = image.width();
    encoder.image_height = image.height();
    encoder.input_components = channels;
    encoder.in_color_space = color;
    jpeg_set_defaults(&encoder);
    jpeg_set_quality(&encoder, quality.load(), TRUE);
    jpeg_start_compress(&encoder, TRUE);
    while (encoder.next_scanline < encoder.image_height) {
        auto row = reinterpret_cast<JSAMPROW>(const_cast<char *>(image.data().data()) +
                                               size_t(encoder.next_scanline) * image.step());
        jpeg_write_scanlines(&encoder, &row, 1);
    }
    jpeg_finish_compress(&encoder);
    jpeg_destroy_compress(&encoder);
    if (fclose(file) == 0) std::rename(temp.c_str(), imagePath.c_str());
}

static void onImage(ConstImageStampedPtr &msg) { saveImage(msg->image()); }
static void onImages(ConstImagesStampedPtr &msg) {
    if (msg->image_size()) saveImage(msg->image(0));
}

static void snapshot(const std::string &world) {
    dirty = false;
    auto response = transport::request(world, "scene_info", "", common::Time(3, 0));
    msgs::Scene scene;
    std::string data;
    if (!response || response->type() != scene.GetTypeName() ||
        !scene.ParseFromString(response->serialized_data()) ||
        !google::protobuf::util::MessageToJsonString(scene, &data).ok()) {
        dirty = true;
        return;
    }
    writeEvent("{\"scene\":" + data + "}");
}

// Use Gazebo's own mesh importers, including COLLADA transforms and units.
// Three vertices per triangle, each with float32 XYZ and diffuse RGB.
static int exportMesh(const std::string &input, const std::string &part, const std::string &output) {
    const auto *mesh = common::MeshManager::Instance()->Load(input);
    if (!mesh) return 1;
    std::ofstream file(output, std::ios::binary);
    for (unsigned i = 0; i < mesh->GetSubMeshCount(); ++i) {
        const auto *sub = mesh->GetSubMesh(i);
        if (!part.empty() && sub->GetName() != part) continue;
        if (sub->GetPrimitiveType() != common::SubMesh::TRIANGLES) continue;
        const auto index = sub->GetMaterialIndex();
        const auto *mat = index < mesh->GetMaterialCount() ? mesh->GetMaterial(index) : nullptr;
        const auto rgb = mat ? mat->Diffuse() : ignition::math::Color(0.27, 0.34, 0.4);
        for (unsigned j = 0; j < sub->GetIndexCount(); ++j) {
            const auto point = sub->Vertex(sub->GetIndex(j));
            float xyz[] = {float(point.X()), float(point.Y()), float(point.Z()), rgb.R(), rgb.G(), rgb.B()};
            file.write(reinterpret_cast<const char *>(xyz), sizeof(xyz));
        }
    }
    return file && file.tellp() > 0 ? 0 : 1;
}

// Use Gazebo's terrain reader for both image heightmaps and georeferenced DEMs.
static int exportTerrain(const std::string &input, const std::string &params, const std::string &output) {
    std::unique_ptr<common::HeightmapData> data(common::HeightmapDataLoader::LoadTerrainFile(input));
    if (!data || data->GetWidth() != data->GetHeight() || data->GetWidth() < 2) return 1;
    std::istringstream args(params);
    int sampling;
    double x, y, z;
    if (!(args >> sampling >> x >> y >> z) || sampling < 1 || sampling > 32) return 1;
    const size_t count = (size_t(data->GetWidth()) - 1) * sampling + 1;
    if (count > 4097) return 1;
    const auto peak = data->GetMaxElevation();
    ignition::math::Vector3d size(x, y, z);
    ignition::math::Vector3d scale(x / count, y / count, peak ? std::abs(z) / peak : 1);
    std::vector<float> heights;
    data->FillHeightMap(sampling, count, size, scale, false, heights);
    if (heights.size() != count * count) return 1;
    std::ofstream file(output, std::ios::binary);
    file.write(reinterpret_cast<const char *>(heights.data()), heights.size() * sizeof(float));
    return file ? 0 : 1;
}

int main(int argc, char **argv) {
    if (argc == 5 && std::string(argv[1]) == "--heightmap")
        return exportTerrain(argv[2], argv[3], argv[4]);
    if (argc == 5 && std::string(argv[1]) == "--mesh")
        return exportMesh(argv[2], argv[3], argv[4]);
    if (argc != 3) return 2;
    const std::string world = argv[1];
    imagePath = argv[2];
    client::setup();
    transport::NodePtr node(new transport::Node());
    node->Init(world);
    auto poses = node->Subscribe("~/pose/info", onPoses);
    auto stats = node->Subscribe("~/world_stats", onStats);
    auto models = node->Subscribe("~/model/info", onModel);
    transport::SubscriberPtr camera;
    std::string active;
    for (std::string line; std::getline(std::cin, line);) {
        Json::Value request;
        std::istringstream input(line);
        if (!(input >> request)) continue;
        if (!worldReady) continue;
        if (request["refresh"].asBool() || dirty) snapshot(world);
        Json::Value topics(Json::arrayValue);
        const auto single = transport::getAdvertisedTopics("gazebo.msgs.ImageStamped");
        const auto multi = transport::getAdvertisedTopics("gazebo.msgs.ImagesStamped");
        for (const auto &topic : single) topics.append(topic);
        for (const auto &topic : multi) topics.append(topic);
        Json::Value event;
        event["cameras"] = topics;
        send(event);
        quality = std::clamp(request["quality"].asInt(), 25, 95);
        fps = std::clamp(request["fps"].asInt(), 1, 30);
        auto next = request["camera"].asString();
        if (next == active && (next.empty() || std::find(single.begin(), single.end(), next) != single.end() ||
                               std::find(multi.begin(), multi.end(), next) != multi.end())) continue;
        camera.reset();
        std::remove(imagePath.c_str());
        active.clear();
        if (std::find(single.begin(), single.end(), next) != single.end())
            camera = node->Subscribe(next, onImage);
        else if (std::find(multi.begin(), multi.end(), next) != multi.end())
            camera = node->Subscribe(next, onImages);
        if (camera) active = next;
        Json::Value state;
        state["active"] = active;
        send(state);
    }
    client::shutdown();
}
