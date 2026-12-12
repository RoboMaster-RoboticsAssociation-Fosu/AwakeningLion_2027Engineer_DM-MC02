#pragma once
#include <cmath>
#include <map>
#include <stdexcept>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QSettings>
#include <QCoreApplication>
#include <QVariantMap>
#include "robot_model.hpp"

namespace arm_v2_cat
{
/** Persistent named feedback snapshots and a versioned JSON backup, independent of motion requests. */
class PoseStore
{
public:
    using States = std::map<QString, QVariantMap>;

    /** Read the existing local settings format; initial is always supplied by SRDF. */
    static States load()
    {
        QSettings settings("vr_right_arm", "poses_" + QCoreApplication::applicationName());
        States states;
        const int count = settings.beginReadArray("poses");
        for (int index = 0; index < count; ++index) {
            settings.setArrayIndex(index);
            const auto name = settings.value("name").toString().trimmed();
            const auto joints = settings.value("joints").toMap();
            if (!name.isEmpty() && name != "initial" && !joints.isEmpty()) {
                states.emplace(name, joints);
            }
        }
        settings.endArray();
        return states;
    }

    /** Atomically sync the whole user list; callers update their visible list only after success. */
    static bool save(const States & states)
    {
        QSettings settings("vr_right_arm", "poses_" + QCoreApplication::applicationName());
        settings.setAtomicSyncRequired(true);
        settings.remove("poses");
        settings.beginWriteArray("poses", static_cast<int>(states.size()));
        int index = 0;
        for (const auto & [name, joints] : states) {
            settings.setArrayIndex(index++);
            settings.setValue("name", name);
            settings.setValue("joints", joints);
        }
        settings.endArray();
        settings.sync();
        return settings.status() == QSettings::NoError;
    }

    /** Exact runtime joint names and finite in-range numbers are required for imported snapshots. */
    static void validate(const QVariantMap & joints, const RobotModelInfo & model)
    {
        if (joints.size() != static_cast<int>(model.joint_names.size()) || model.joint_names.empty()) {
            throw std::runtime_error("姿态的关节集合与当前模型不符。");
        }
        for (std::size_t index = 0; index < model.joint_names.size(); ++index) {
            const auto name = QString::fromStdString(model.joint_names[index]);
            bool numeric = false;
            const double value = joints.value(name).toDouble(&numeric);
            const auto & [lower, upper] = model.joint_limits[index];
            if (!joints.contains(name) || !numeric || !std::isfinite(value) || value < lower || value > upper) {
                throw std::runtime_error("姿态含无效数值或超出关节限位。");
            }
        }
    }

    /** QSaveFile preserves an existing backup if the new export cannot finish. */
    static void export_file(const QString & path, const States & states)
    {
        QJsonArray poses;
        for (const auto & [name, joints] : states) {
            poses.append(QJsonObject{{"name", name}, {"joints", QJsonObject::fromVariantMap(joints)}});
        }
        QSaveFile file(path);
        const QByteArray bytes = QJsonDocument(QJsonObject{{"version", 1}, {"poses", poses}})
            .toJson(QJsonDocument::Indented);
        if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit()) {
            throw std::runtime_error("无法完整写入姿态备份。");
        }
    }

    /** Parse and validate all entries before any merge; duplicate names are resolved by the window. */
    static States import_file(const QString & path, const RobotModelInfo & model)
    {
        QFile file(path);
        if (!file.open(QIODevice::ReadOnly) || file.size() > Settings("runtime.yaml").get<int>("gui.pose_import_max_bytes")) {
            throw std::runtime_error("无法读取姿态备份，或文件超过配置大小限制。");
        }
        QJsonParseError error;
        const auto document = QJsonDocument::fromJson(file.readAll(), &error);
        const auto root = document.object();
        if (error.error != QJsonParseError::NoError || !document.isObject() ||
            root.value("version").toDouble(-1) != 1 || !root.value("poses").isArray()) {
            throw std::runtime_error("姿态备份格式或版本不正确。");
        }
        States states;
        for (const auto entry : root.value("poses").toArray()) {
            const auto object = entry.toObject();
            const auto name = object.value("name").toString().trimmed();
            const auto joint_object = object.value("joints");
            if (name.isEmpty() || name == "initial" || !joint_object.isObject() || states.count(name)) {
                throw std::runtime_error("姿态备份含空名称、保留名称或重复名称。");
            }
            for (const auto & value : joint_object.toObject()) {
                if (!value.isDouble()) { throw std::runtime_error("关节角度必须为 JSON 数字。"); }
            }
            const auto joints = joint_object.toObject().toVariantMap();
            validate(joints, model);
            states.emplace(name, joints);
        }
        return states;
    }
};
}

