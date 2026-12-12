// CoRig's right-hand adapter. ROS owns calibration, motion planning, collision checks and execution.
#include <corig/plugin.h>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QProcess>
#include <QProcessEnvironment>
#include <QTcpSocket>
#include <QUuid>
#include <windows.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace {
using Clock = std::chrono::steady_clock;
qint64 monoMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch()).count();
}

// Locate the packaged helper and supervisor in this DLL's materialized plugin directory.
QString binaryDirectory() {
    static const int anchor = 0;
    HMODULE module = nullptr;
    wchar_t path[32768];
    if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                            reinterpret_cast<LPCWSTR>(&anchor), &module)) return {};
    const DWORD n = GetModuleFileNameW(module, path, 32768);
    return n && n < 32768 ? QFileInfo(QString::fromWCharArray(path, n)).absolutePath() : QString{};
}

// Map the SteamVR device selected by physical role. Missing or ambiguous tracking explicitly invalidates the hand.
QVariantMap rightHand(const QVariantMap &frame) {
    QVariantMap device;
    for (const auto &entry : frame.value("devices").toList()) {
        const auto item = entry.toMap();
        if (item.value("role").toString() != "right" || !item.value("connected").toBool()) continue;
        if (!device.isEmpty()) return {{"connected", false}};
        device = item;
    }
    const auto buttons = device.value("buttons").toMap();
    const bool live = frame.value("runtime_ready").toBool() && !device.isEmpty();
    return {{"connected", live}, {"pose_valid", live && device.value("pose_valid").toBool()},
            {"input_valid", live && device.value("input_valid").toBool()},
            {"system_available", device.value("system_button_available").toBool()},
            {"system_pressed", buttons.value("system_pressed").toBool()},
            {"menu_pressed", buttons.value("menu_pressed").toBool()},
            {"grip_pressed", buttons.value("grip_pressed").toBool()},
            {"touchpad_pressed", buttons.value("touchpad_pressed").toBool()},
            {"trigger", device.value("trigger").toDouble()}, {"position", device.value("position")},
            {"quaternion", device.value("quaternion")}};
}

class RightArm final : public corig::Node {
public:
    using Node::Node;
    ~RightArm() override { stop(); }
    double sourceInterval() const override { return .015; }

    corig::NodeResult start(const corig::BatchContext &) override {
        session_ = QUuid::createUuid().toString(QUuid::WithoutBraces);
        frameSeq_ = pulseSeq_ = 0; launchAttempted_ = false; launchError_.clear(); vrError_.clear();
        if (config_.value("manage_steamvr").toBool()) {
            const auto dir = binaryDirectory();
            const auto helper = QDir(dir).filePath("SteamVrSession.exe");
            if (!dir.isEmpty() && QFileInfo::exists(helper)) {
                // The extracted helper uses the desktop application's Qt runtime, including when opened via file association.
                auto environment = QProcessEnvironment::systemEnvironment();
                environment.insert("PATH", QDir::toNativeSeparators(QCoreApplication::applicationDirPath()) + ";" + environment.value("PATH"));
                vrProcess_.setProcessEnvironment(environment);
                vrProcess_.start(helper, {"--parent", QString::number(QCoreApplication::applicationPid())});
            } else vrError_ = "找不到 SteamVR 会话助手";
        }
        resume();
        return {};
    }
    void resume() override {
        Node::resume(); active_ = true; nextConnect_ = 0;
        lastHand_ = 0;
        state_ = {{"running", true}, {"ros_connected", false}, {"ready", false}, {"hand_valid", false}};
    }
    void pause() override {
        active_ = false;
        if (socket_ && socket_->state() == QAbstractSocket::ConnectedState) {
            send({{"type","pause"}});
            socket_->flush();
            if (socket_->bytesToWrite()) socket_->waitForBytesWritten(35);
        }
        disconnectPeer({});
        state_["running"] = false;
    }
    void stop() override {
        pause();
        // Closing the input pipe stops only a simulation launched by this node. An existing ROS scene has no pipe here.
        if (rosProcess_.state() != QProcess::NotRunning) {
            rosProcess_.closeWriteChannel();
            rosProcess_.waitForFinished(7600);
        }
        if (vrProcess_.state() != QProcess::NotRunning) {
            if (auto handle = GetModuleHandleW(L"SteamVR.dll")) {
                if (auto prepare = reinterpret_cast<void (*)()>(GetProcAddress(handle,"corigSteamVrPrepareShutdown"))) prepare();
            }
            vrProcess_.write("stop\n"); vrProcess_.closeWriteChannel();
            vrProcess_.waitForFinished(15000);
        }
        socket_.reset();
    }
protected:
    corig::NodeResult process(const corig::Values &changes, const corig::BatchContext &, bool) override {
        if (!active_) return {};
        const auto now = monoMs();
        pollHelpers();
        corig::Values out;
        if (pollPeer(now, out) && changes.contains("frame")) {
            const auto frame = changes.value("frame").toMap();
            bool validTime = false;
            const auto sampled = frame.value("monotonic_ms").toLongLong(&validTime);
            if (frame.value("schema").toInt()==1 && validTime && sampled > lastInput_ && sampled <= now+5 &&
                now-sampled <= config_.value("input_timeout_ms").toInt() && clockReady_ &&
                state_.value("ros_connected").toBool() && socket_->bytesToWrite() == 0) {
                auto hand = rightHand(frame);
                send({{"type","frame"},{"schema",2},{"sequence",QString::number(++frameSeq_)},{"session",session_},
                      {"sample_mono_ms",QString::number(sampled+offset_)},{"right",QJsonObject::fromVariantMap(hand)}});
                lastInput_ = sampled;
                lastHand_ = hand.value("pose_valid").toBool() && hand.value("input_valid").toBool() ? sampled : 0;
            }
        }
        state_["hand_valid"] = lastHand_ > 0 && now-lastHand_ <= config_.value("input_timeout_ms").toInt();
        state_["running"] = true;
        state_["error"] = !launchError_.isEmpty() ? launchError_ : !transportError_.isEmpty() ? transportError_ : vrError_;
        if (state_ != lastPublished_) { lastPublished_ = state_; out.insert("status", state_); }
        return out.isEmpty() ? corig::NodeResult{} : corig::NodeResult::output(out);
    }
private:
    std::unique_ptr<QTcpSocket> socket_;
    QProcess rosProcess_, vrProcess_;
    QByteArray buffer_, helperBuffer_;
    QString session_, transportError_, launchError_, vrError_;
    QVariantMap lastPublished_;
    qint64 nextConnect_ = 0, connectedAt_ = 0, lastStatus_ = 0, lastProbe_ = 0, offset_ = 0;
    qint64 lastInput_ = 0, lastHand_ = 0, lastPulse_ = 0, lastStatusSequence_ = -1;
    quint64 frameSeq_ = 0, pulseSeq_ = 0;
    bool active_ = false, clockReady_ = false, launchAttempted_ = false;

    void send(const QJsonObject &object) {
        socket_->write(QJsonDocument(object).toJson(QJsonDocument::Compact)+'\n'); socket_->flush();
    }
    // A lost peer invalidates both clock alignment and buffered input. Reconnect begins with a new handshake.
    void disconnectPeer(const QString &reason) {
        if (socket_) socket_->abort();
        buffer_.clear(); clockReady_ = false; lastStatus_ = lastInput_ = lastHand_ = lastProbe_ = 0;
        lastStatusSequence_ = -1; lastPulse_ = 0;
        state_.remove("right"); state_["ros_connected"] = false; state_["ready"] = false; state_["hand_valid"] = false;
        transportError_ = reason;
    }
    void launchSimulation() {
        if (launchAttempted_ || !config_.value("auto_start").toBool() ||
            config_.value("host").toString()!="127.0.0.1" || config_.value("port").toInt()!=18792) return;
        launchAttempted_ = true;
        QFile owner(QDir(binaryDirectory()).filePath("../run_owned_ros.py"));
        if (!owner.open(QIODevice::ReadOnly)) { launchError_ = "找不到 ROS 会话启动文件"; return; }
        rosProcess_.setStandardOutputFile(QProcess::nullDevice());
        rosProcess_.start("wsl.exe", {"-d","Ubuntu-24.04-E","--exec","python3","-c",QString::fromUtf8(owner.readAll()),
                                       "bash","/home/xuyan/workspace/vr_right_arm_ws/scripts/start_right_arm.sh"});
    }
    void pollHelpers() {
        if (launchAttempted_ && rosProcess_.error()==QProcess::FailedToStart)
            launchError_ = "无法启动 WSL：" + rosProcess_.errorString();
        if (config_.value("manage_steamvr").toBool() && vrProcess_.error()==QProcess::FailedToStart)
            vrError_ = "无法启动 SteamVR 会话助手：" + vrProcess_.errorString();
        if (rosProcess_.state()!=QProcess::NotRunning) rosProcess_.waitForFinished(0);
        if (rosProcess_.isOpen()) {
            const auto error = QString::fromUtf8(rosProcess_.readAllStandardError()).trimmed();
            if (!error.isEmpty() && rosProcess_.state()==QProcess::NotRunning) launchError_ = error.right(240);
        }
        if (vrProcess_.state()!=QProcess::NotRunning) {
            vrProcess_.waitForReadyRead(0);
            helperBuffer_ += vrProcess_.readAllStandardOutput();
            while (helperBuffer_.contains('\n')) {
                const auto end = helperBuffer_.indexOf('\n');
                const auto msg = QJsonDocument::fromJson(helperBuffer_.left(end)).object();
                helperBuffer_.remove(0,end+1);
                if (!msg.value("error").toString().isEmpty()) vrError_ = msg.value("error").toString();
            }
        }
    }
    bool pollPeer(qint64 now, corig::Values &out) {
        if (!socket_) socket_ = std::make_unique<QTcpSocket>();
        if (socket_->state()!=QAbstractSocket::ConnectedState) {
            if (now<nextConnect_) return false;
            disconnectPeer("等待单臂 ROS 连接"); nextConnect_ = now+400;
            socket_->connectToHost(config_.value("host").toString(), static_cast<quint16>(config_.value("port").toUInt()));
            if (!socket_->waitForConnected(12)) { socket_->abort(); launchSimulation(); return false; }
            socket_->setSocketOption(QAbstractSocket::LowDelayOption,1);
            connectedAt_ = now; transportError_ = "等待单臂状态";
        }
        if (now-lastProbe_ >= (clockReady_ ? 1500 : 100)) {
            lastProbe_ = now; send({{"type","clock"},{"client_ms",QString::number(now)}});
        }
        if (!socket_->bytesAvailable()) socket_->waitForReadyRead(0);
        buffer_ += socket_->readAll();
        if (buffer_.size()>65536) { disconnectPeer("ROS 状态帧过长"); return false; }
        qsizetype end;
        while ((end=buffer_.indexOf('\n'))>=0) {
            const auto msg=QJsonDocument::fromJson(buffer_.left(end)).object();
            buffer_.remove(0,end+1);
            if (msg.value("type")=="clock") {
                bool clientOK=false, serverOK=false;
                auto echoed=msg["client_ms"].toVariant().toLongLong(&clientOK);
                auto remote=msg["monotonic_ms"].toVariant().toLongLong(&serverOK);
                if (clientOK && serverOK && echoed==lastProbe_ && remote>0 && now>=echoed && now-echoed<=45) {
                    offset_=remote-(echoed+(now-echoed)/2); clockReady_=true;
                }
            } else if (msg.value("type")=="status") receiveStatus(msg,now,out);
        }
        if (now-(lastStatus_ ? lastStatus_ : connectedAt_)>config_.value("status_timeout_ms").toInt()) {
            disconnectPeer("单臂 ROS 状态超时"); return false;
        }
        return socket_->state()==QAbstractSocket::ConnectedState;
    }
    void receiveStatus(const QJsonObject &msg,qint64 now,corig::Values &out) {
        bool seqOK=false, stampOK=false;
        const auto seq=msg["sequence"].toVariant().toLongLong(&seqOK);
        const auto stamp=msg["monotonic_ms"].toVariant().toLongLong(&stampOK);
        const auto age=now+offset_-stamp;
        if (!clockReady_ || !seqOK || !stampOK || seq<=lastStatusSequence_ || age < -30 ||
            age>config_.value("status_timeout_ms").toInt() || msg["schema"].toInt()!=2 ||
            msg["backend"]!="standalone_fcl" || !msg["right"].isObject() || msg.contains("left")) return;
        lastStatusSequence_=seq; lastStatus_=now; transportError_.clear(); launchError_.clear();
        const auto arm=msg["right"].toObject();
        state_["right"]=arm.toVariantMap(); state_["ready"]=msg["ready"].toBool(); state_["ros_connected"]=true;
        if (arm["collision"].toBool() && now-lastPulse_>=std::max(20,msg["haptic_interval_ms"].toInt(100))) {
            lastPulse_=now;
            out.insert("haptic",QVariantMap{{"sequence",QString::number(++pulseSeq_)},{"left",false},{"right",true},
                                            {"issued_mono_ms",QString::number(now)},
                                            {"pulse_us",std::clamp(msg["pulse_us"].toInt(),0,3999)}});
        }
    }
};
class Plugin final : public QObject, public corig::NativePlugin {
    Q_OBJECT
    Q_PLUGIN_METADATA(IID CoRigNativePlugin_iid)
    Q_INTERFACES(corig::NativePlugin)
public:
    std::unique_ptr<corig::Node> create(QVariantMap node,QVariantMap def,QVector<corig::Port> ports,corig::NodeHost host) override {
        return std::make_unique<RightArm>(std::move(node),std::move(def),std::move(ports),std::move(host));
    }
};
}
#include "right_arm_vr.moc"
