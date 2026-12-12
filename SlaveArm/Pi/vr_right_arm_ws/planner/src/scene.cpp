#include "standalone.hpp"

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <tinyxml2.h>
#include <urdf_parser/urdf_parser.h>

#include <cmath>
#include <stdexcept>

namespace right_arm
{
namespace
{
using Geometry = std::shared_ptr<fcl::CollisionGeometryd>;

Eigen::Isometry3d origin(const urdf::Pose &p)
{
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
    transform.linear() = Eigen::Quaterniond(p.rotation.w, p.rotation.x, p.rotation.y, p.rotation.z)
        .normalized().toRotationMatrix();
    return transform;
}

/** Import original collision triangles into FCL's bounding-volume hierarchy. */
Geometry load_mesh(const std::filesystem::path &file, const urdf::Vector3 &scale)
{
    Assimp::Importer importer;
    const auto *scene = importer.ReadFile(file.string(), aiProcess_Triangulate | aiProcess_PreTransformVertices);
    if (!scene) { throw std::runtime_error("Cannot load collision mesh " + file.string()); }
    std::vector<fcl::Vector3d> vertices;
    std::vector<fcl::Triangle> triangles;
    for (unsigned i = 0; i < scene->mNumMeshes; ++i)
    {
        const auto &mesh = *scene->mMeshes[i];
        const auto offset = vertices.size();
        for (unsigned v = 0; v < mesh.mNumVertices; ++v)
        {
            const auto &p = mesh.mVertices[v];
            vertices.emplace_back(scale.x * p.x, scale.y * p.y, scale.z * p.z);
        }
        for (unsigned f = 0; f < mesh.mNumFaces; ++f)
        {
            const auto &face = mesh.mFaces[f];
            if (face.mNumIndices != 3) { throw std::runtime_error("Non-triangle collision mesh"); }
            triangles.emplace_back(offset + face.mIndices[0], offset + face.mIndices[1], offset + face.mIndices[2]);
        }
    }
    auto result = std::make_shared<fcl::BVHModel<fcl::OBBRSSd>>();
    if (triangles.empty() || result->beginModel() != fcl::BVH_OK ||
        result->addSubModel(vertices, triangles) != fcl::BVH_OK || result->endModel() != fcl::BVH_OK)
    {
        throw std::runtime_error("Invalid collision mesh " + file.string());
    }
    return result;
}

Geometry geometry(const urdf::Geometry &shape, const std::filesystem::path &assets)
{
    switch (shape.type)
    {
    case urdf::Geometry::BOX: {
        const auto d = static_cast<const urdf::Box &>(shape).dim;
        return std::make_shared<fcl::Boxd>(d.x, d.y, d.z);
    }
    case urdf::Geometry::CYLINDER: {
        const auto &c = static_cast<const urdf::Cylinder &>(shape);
        return std::make_shared<fcl::Cylinderd>(c.radius, c.length);
    }
    case urdf::Geometry::SPHERE:
        return std::make_shared<fcl::Sphered>(static_cast<const urdf::Sphere &>(shape).radius);
    case urdf::Geometry::MESH: {
        const auto &m = static_cast<const urdf::Mesh &>(shape);
        return load_mesh(assets / m.filename, m.scale);
    }
    default:
        throw std::runtime_error("Unsupported robot collision shape");
    }
}

std::pair<std::string, std::string> pair_key(const std::string &a, const std::string &b)
{
    return a < b ? std::pair{a, b} : std::pair{b, a};
}

bool intersects(const fcl::CollisionObjectd &a, const fcl::CollisionObjectd &b)
{
    if (!a.getAABB().overlap(b.getAABB())) { return false; }
    fcl::CollisionResultd result;
    return fcl::collide(&a, &b, fcl::CollisionRequestd(1, false), result) > 0;
}

std::vector<double> numbers(const YAML::Node &node, std::size_t count)
{
    const auto values = node.as<std::vector<double>>();
    if (values.size() != count || !std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); }))
    {
        throw std::invalid_argument("Expected a vector of " + std::to_string(count) + " finite values");
    }
    return values;
}
} // namespace

Eigen::Isometry3d read_pose(const YAML::Node &node)
{
    const auto xyz = numbers(node["xyz"], 3);
    const auto xyzw = numbers(node["xyzw"], 4);
    const Eigen::Quaterniond q(xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
    if (std::abs(q.norm() - 1.0) > 0.001) { throw std::invalid_argument("Invalid pose quaternion"); }
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
    pose.linear() = q.normalized().toRotationMatrix();
    return pose;
}

Scene::Scene(const std::filesystem::path &path)
: model_(urdf::parseURDFFile((path / "right.urdf").string()))
{
    if (!model_) { throw std::runtime_error("Cannot parse right.urdf"); }
    add_link(model_->getRoot(), -1, path);
    frames_.resize(links_.size());
    tinyxml2::XMLDocument semantic;
    if (semantic.LoadFile((path / "right.srdf").c_str()) != tinyxml2::XML_SUCCESS)
    {
        throw std::runtime_error("Cannot parse right.srdf");
    }
    const auto *root = semantic.RootElement();
    std::set<std::pair<std::string, std::string>> excluded;
    for (auto *item = root->FirstChildElement("disable_collisions"); item; item = item->NextSiblingElement("disable_collisions"))
    {
        excluded.insert(pair_key(item->Attribute("link1"), item->Attribute("link2")));
    }
    for (auto *state = root->FirstChildElement("group_state"); state; state = state->NextSiblingElement("group_state"))
    {
        if (std::string(state->Attribute("name")) != "initial") { continue; }
        for (auto *joint = state->FirstChildElement("joint"); joint; joint = joint->NextSiblingElement("joint"))
        {
            initial_.at(joint->Attribute("name")) = joint->DoubleAttribute("value");
        }
    }
    for (std::size_t a = 0; a < bodies_.size(); ++a)
    {
        for (std::size_t b = a + 1; b < bodies_.size(); ++b)
        {
            if (bodies_[a].link != bodies_[b].link && !excluded.count(pair_key(bodies_[a].name, bodies_[b].name)))
            {
                pairs_.emplace_back(a, b);
            }
        }
    }
}

void Scene::add_link(const urdf::LinkConstSharedPtr &link, int parent, const std::filesystem::path &assets)
{
    if (link->name == "right_tool0") { tool_index_ = links_.size(); }
    const auto joint = link->parent_joint;
    const int index = static_cast<int>(links_.size());
    links_.push_back({link->name, parent, joint, joint ? origin(joint->parent_to_joint_origin_transform) :
                                                       Eigen::Isometry3d::Identity()});
    if (joint && joint->type != urdf::Joint::FIXED)
    {
        if (!joint->limits || joint->mimic ||
            (joint->type != urdf::Joint::REVOLUTE && joint->type != urdf::Joint::CONTINUOUS))
        {
            throw std::runtime_error("Unsupported movable joint " + joint->name);
        }
        initial_[joint->name] = std::clamp(0.0, joint->limits->lower, joint->limits->upper);
    }
    // Only the right wrist, fingers and tool may contact the object during the grasp approach.
    const unsigned energy_contact = link->name == "right_link_008" || link->name == "right_link_009_1" ||
        link->name == "right_link_009_2" || link->name == "right_tool0" ? 1u : 0u;
    for (const auto &shape : link->collision_array)
    {
        bodies_.push_back({static_cast<std::size_t>(index), origin(shape->origin), link->name,
                           fcl::CollisionObjectd(geometry(*shape->geometry, assets)), energy_contact});
    }
    for (const auto &child : link->child_links) { add_link(child, index, assets); }
}

Snapshot Scene::initial() const { return initial_; }

Snapshot Scene::snapshot(const YAML::Node &request) const
{
    Snapshot result;
    for (const auto &item : request)
    {
        const auto name = item.first.as<std::string>();
        if (!initial_.count(name) || !result.emplace(name, item.second.as<double>()).second)
        {
            throw std::invalid_argument("Unknown or duplicate joint " + name);
        }
    }
    if (result.size() != initial_.size()) { throw std::invalid_argument("Full right-arm and gripper joint snapshot required"); }
    return result;
}

void Scene::set_obstacles(const YAML::Node &node)
{
    std::vector<Body> next;
    for (const auto &item : node)
    {
        const auto shape = item["shape"].as<std::string>();
        const auto size = numbers(item["size"], shape == "box" ? 3 : shape == "cylinder" ? 2 : 1);
        if (*std::min_element(size.begin(), size.end()) <= 0.0)
        {
            throw std::invalid_argument("Obstacle dimensions must be positive");
        }
        Geometry geom;
        if (shape == "box") { geom = std::make_shared<fcl::Boxd>(size[0], size[1], size[2]); }
        else if (shape == "cylinder") { geom = std::make_shared<fcl::Cylinderd>(size[0], size[1]); }
        else if (shape == "sphere") { geom = std::make_shared<fcl::Sphered>(size[0]); }
        else { throw std::invalid_argument("Unsupported obstacle shape " + shape); }
        const auto transform = read_pose(item["pose"]);
        next.push_back({0, transform, item["name"].as<std::string>(), fcl::CollisionObjectd(geom, transform)});
    }
    obstacles_.swap(next);
}

void Scene::set_energy(const std::filesystem::path &mesh, const Eigen::Isometry3d &pose, double scale,
                       std::optional<Eigen::Isometry3d> tool_offset, bool simulate_grasp)
{
    if (!std::isfinite(scale) || scale <= 0.) { throw std::invalid_argument("Invalid energy mesh scale"); }
    if (!energy_mesh_ || energy_mesh_path_ != mesh || energy_scale_ != scale) {
        urdf::Vector3 dimensions;
        dimensions.x = dimensions.y = dimensions.z = scale;
        energy_mesh_ = load_mesh(mesh, dimensions);
        energy_mesh_path_ = mesh;
        energy_scale_ = scale;
    }
    tool_offset_ = tool_offset;
    simulate_grasp_ = simulate_grasp;
    energy_.emplace(energy_mesh_, pose);
}

bool Scene::update_frames(const Snapshot &positions, std::string *reason)
{
    for (std::size_t i = 0; i < links_.size(); ++i)
    {
        const auto &link = links_[i];
        const auto &joint = link.joint;
        frames_[i] = link.parent < 0 ? link.origin : frames_[link.parent] * link.origin;
        if (!joint || joint->type == urdf::Joint::FIXED) { continue; }
        const double q = positions.at(joint->name);
        if (!std::isfinite(q) || (joint->type != urdf::Joint::CONTINUOUS &&
            (q < joint->limits->lower || q > joint->limits->upper)))
        {
            if (reason) { *reason = "Joint bounds: " + joint->name; }
            return false;
        }
        frames_[i].rotate(Eigen::AngleAxisd(q, Eigen::Vector3d(joint->axis.x, joint->axis.y, joint->axis.z).normalized()));
    }
    return true;
}

std::map<std::string, Eigen::Isometry3d> Scene::link_poses(const Snapshot &positions)
{
    if (!update_frames(positions, nullptr)) { throw std::invalid_argument("Invalid preview joint snapshot"); }
    std::map<std::string, Eigen::Isometry3d> result;
    for (std::size_t i = 0; i < links_.size(); ++i) { result.emplace(links_[i].name, frames_[i]); }
    return result;
}

unsigned Scene::finger_contacts(const Snapshot &positions)
{
    if (!energy_ || tool_offset_ || !update_frames(positions, nullptr)) { return 0; }
    unsigned mask = 0;
    for (auto &body : bodies_) {
        const unsigned bit = body.name == "right_link_009_1" ? 1u : body.name == "right_link_009_2" ? 2u : 0u;
        if (!bit || (bit & mask)) { continue; }
        body.object.setTransform(frames_[body.link] * body.origin);
        body.object.computeAABB();
        if (intersects(body.object, *energy_)) { mask |= bit; }
    }
    return mask;
}

bool Scene::valid(const Snapshot &positions, std::string *reason, unsigned energy_contact)
{
    ++checks_;
    if (!update_frames(positions, reason)) { return false; }
    for (auto &body : bodies_)
    {
        body.object.setTransform(frames_[body.link] * body.origin);
        body.object.computeAABB();
    }
    for (const auto &[a, b] : pairs_)
    {
        if (intersects(bodies_[a].object, bodies_[b].object))
        {
            if (reason) {
                // Fixed scenery can also be attached to world in the supplied URDF.
                const auto fixed_scenery = [&](std::size_t body) {
                    for (int i = static_cast<int>(bodies_[body].link); i >= 0; i = links_[i].parent) {
                        const auto &link = links_[i];
                        if (link.name == "right_base_link" ||
                            (link.joint && link.joint->type != urdf::Joint::FIXED)) return false;
                    }
                    return true;
                };
                const char *kind = fixed_scenery(a) || fixed_scenery(b) ? "Obstacle collision: " : "Self collision: ";
                *reason = kind + bodies_[a].name + " / " + bodies_[b].name;
            }
            return false;
        }
    }
    for (const auto &obstacle : obstacles_)
    {
        for (const auto &body : bodies_)
        {
            if (intersects(body.object, obstacle.object))
            {
                if (reason) { *reason = "Obstacle collision: " + body.name + " / " + obstacle.name; }
                return false;
            }
        }
    }
    if (energy_) {
        if (simulate_grasp_ && !tool_offset_) {
            // The existing grasp planner permits terminal wrist/jaw contact in its final approach.
            // Keep that allowance during closure and withdrawal only inside the aligned jaw pocket.
            const auto aligned = frames_[tool_index_].inverse() * energy_->getTransform();
            const auto &v = aligned.translation();
            if (std::abs(v.x()) < .015 && std::abs(v.y()) < .04 && std::abs(v.z()) < .0475 &&
                std::abs(aligned.linear()(1,2)) > .94) { energy_contact |= 1u; }
        }
        if (tool_offset_) {
            energy_->setTransform(frames_[tool_index_] * *tool_offset_);
            energy_->computeAABB();
            energy_contact |= 1u;
            for (const auto &obstacle : obstacles_) {
                if (intersects(*energy_, obstacle.object)) {
                    if (reason) { *reason = "Obstacle collision: energy_unit / " + obstacle.name; }
                    return false;
                }
            }
        }
        for (const auto &body : bodies_) {
            if ((energy_contact & body.energy_contact) != 0) { continue; }
            if (intersects(body.object, *energy_)) {
                if (reason) { *reason = "Obstacle collision: " + body.name + " / energy_unit"; }
                return false;
            }
        }
    }
    return true;
}
} // namespace right_arm
