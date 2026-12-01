// N-agent 802.11 ad hoc scenario with one ghost node + one TapBridge per agent.
// All parameters come from the experiment YAML (no magic numbers here).
// Real packets enter/leave through TAP devices created by the orchestrator.
//
//   wifi_adhoc_tap --config=<experiment.yaml> [--log-dir=<dir>] [--duration=<s>]
// network.wifi.standard: 80211a (default), 80211g, 80211n, 80211ac or 80211ax; optional network.wifi.band: 5GHZ | 2_4GHZ.
// Every key added after the first release is optional and its default reproduces the earlier behaviour
// (docs/CONFIGURATION.md lists them with the ns-3 attribute each one sets).

#include "correlated-shadowing-loss-model.h"

#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/propagation-module.h"
#include "ns3/realtime-simulator-impl.h"
#include "ns3/tap-bridge-module.h"
#include "ns3/wifi-module.h"

#include <yaml-cpp/yaml.h>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <csignal>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <thread>

using namespace ns3;

namespace
{

struct AgentCfg
{
    std::string name;
    std::string tap;
    Vector position; // initial ghost-node position (world frame, meters)
};

// One entry of network.channel.loss; which fields are used depends on `type`.
struct LossCfg
{
    std::string type; // LogDistance | CorrelatedShadowing | Nakagami
    // LogDistance
    double exponent = 0;    // path-loss exponent n (dimensionless)
    double refDistance = 0; // d0, m
    double refLoss = 0;     // loss at d0, dB
    // CorrelatedShadowing (correlated-shadowing-loss-model.h, Gudmundson 1991)
    double sigmaDb = 0;     // shadowing standard deviation, dB
    double decorrM = 0;     // decorrelation distance, m
    int64_t stream = 0;     // first RNG stream index passed to AssignStreams (fixed for reproducibility)
    // Nakagami
    double m = 0;           // Nakagami shape parameter, used for m0, m1 and m2 (all distance ranges)
};

struct Cfg
{
    bool poseEnabled = false;
    std::string poseAddr;
    int posePort = 0;
    std::string name;
    double durationS;
    std::string logDir;
    std::string syncMode;
    double hardLimitS;
    double maxLagMs;
    std::string rateManager = "ConstantRate"; // ConstantRate | Minstrel | MinstrelHt
    std::string dataMode;                     // ConstantRate only
    std::string ctrlMode;                     // ConstantRate only
    std::string standard = "80211a";
    std::string band = "5GHZ"; // 5GHZ | 2_4GHZ
    int channelNumber = 0;     // 0 = the standard's default channel in the band
    int channelWidthMhz = 0;   // 0 = the standard's default width
    int spatialStreams = 1;
    bool shortGi = false;
    int macQueueMaxPackets = -1;   // <0 = ns-3 default (500 packets in 3.48)
    double macQueueMaxDelayMs = -1; // <0 = ns-3 default (500 ms in 3.48)
    double txPowerDbm;
    int retryLimit; // <0 = ns-3 default
    double rxNoiseFigureDb = 7.0;
    double preambleMinRssiDbm = -82.0;
    double preambleSnrDb = 4.0;
    double ccaEdDbm = -62.0;
    double rxSensDbm = -101.0;
    double linkLogIntervalS = 0.5; // pair_rssi.csv sampling period (simulated seconds); 0 disables
    std::string errorModel = "TableBased";
    std::vector<LossCfg> loss;
    std::vector<AgentCfg> agents;
};

std::string
Replace(std::string s, const std::string& from, const std::string& to)
{
    for (size_t p = s.find(from); p != std::string::npos; p = s.find(from, p + to.size()))
    {
        s.replace(p, from.size(), to);
    }
    return s;
}

std::string
Timestamp()
{
    std::time_t t = std::time(nullptr);
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", std::localtime(&t));
    return buf;
}

// network.wifi.standard -> ns-3 standard. The rate strings (data_mode, control_mode) are passed through to ns-3 as
// given, so they must belong to the chosen standard (OfdmRate12Mbps, ErpOfdmRate12Mbps, HtMcs4, VhtMcs4, HeMcs4, ...).
WifiStandard
StandardOf(const std::string& name)
{
    static const std::map<std::string, WifiStandard> known{{"80211a", WIFI_STANDARD_80211a},
                                                           {"80211g", WIFI_STANDARD_80211g},
                                                           {"80211n", WIFI_STANDARD_80211n},
                                                           {"80211ac", WIFI_STANDARD_80211ac},
                                                           {"80211ax", WIFI_STANDARD_80211ax}};
    auto it = known.find(name);
    return it == known.end() ? WIFI_STANDARD_UNSPECIFIED : it->second;
}

Cfg
LoadConfig(const std::string& path)
{
    YAML::Node y = YAML::LoadFile(path);
    Cfg c;
    c.name = y["experiment"]["name"].as<std::string>();
    c.durationS = y["experiment"]["duration_s"].as<double>();
    c.logDir = Replace(Replace(y["experiment"]["log_dir"].as<std::string>(), "${name}", c.name),
                       "${timestamp}",
                       Timestamp());
    c.syncMode = y["time"]["ns3_sync_mode"].as<std::string>();
    c.hardLimitS = y["time"]["ns3_hard_limit_s"].as<double>();
    c.maxLagMs = y["time"]["max_lag_ms"].as<double>();

    auto w = y["network"]["wifi"];
    c.standard = w["standard"].as<std::string>();
    NS_ABORT_MSG_IF(StandardOf(c.standard) == WIFI_STANDARD_UNSPECIFIED,
                    "unsupported network.wifi.standard '" << c.standard
                                                          << "' (supported: 80211a, 80211g, 80211n, 80211ac, 80211ax)");
    c.band = w["band"].as<std::string>(c.standard == "80211g" ? "2_4GHZ" : "5GHZ");
    NS_ABORT_MSG_IF(c.band != "5GHZ" && c.band != "2_4GHZ", "network.wifi.band must be 5GHZ or 2_4GHZ");
    NS_ABORT_MSG_IF(w["mac"].as<std::string>() != "adhoc", "only adhoc MAC supported");
    const bool htCapable = c.standard == "80211n" || c.standard == "80211ac" || c.standard == "80211ax";
    c.rateManager = w["rate_manager"].as<std::string>();
    if (c.rateManager == "ConstantRate")
    {
        NS_ABORT_MSG_IF(!w["data_mode"] || !w["control_mode"],
                        "network.wifi.rate_manager ConstantRate needs network.wifi.data_mode and network.wifi.control_mode");
        c.dataMode = w["data_mode"].as<std::string>();
        c.ctrlMode = w["control_mode"].as<std::string>();
    }
    else if (c.rateManager == "Minstrel")
    {
        // ns-3 3.48 MinstrelWifiManager aborts when HT/VHT/HE is supported
        NS_ABORT_MSG_IF(htCapable,
                        "network.wifi.rate_manager Minstrel needs network.wifi.standard 80211a or 80211g "
                        "(use MinstrelHt for 80211n, 80211ac or 80211ax)");
    }
    else if (c.rateManager == "MinstrelHt")
    {
        NS_ABORT_MSG_IF(!htCapable,
                        "network.wifi.rate_manager MinstrelHt needs network.wifi.standard 80211n, 80211ac or 80211ax");
    }
    else
    {
        NS_ABORT_MSG("unsupported network.wifi.rate_manager '" << c.rateManager
                                                               << "' (supported: ConstantRate, Minstrel, MinstrelHt)");
    }
    c.channelNumber = w["channel_number"].as<int>(c.channelNumber);
    c.channelWidthMhz = w["channel_width_mhz"].as<int>(c.channelWidthMhz);
    NS_ABORT_MSG_IF(c.channelNumber < 0, "network.wifi.channel_number must be >= 0 (0 = standard default)");
    NS_ABORT_MSG_IF(c.channelWidthMhz < 0, "network.wifi.channel_width_mhz must be >= 0 (0 = standard default)");
    c.spatialStreams = w["spatial_streams"].as<int>(c.spatialStreams);
    NS_ABORT_MSG_IF(c.spatialStreams < 1 || c.spatialStreams > 4,
                    "network.wifi.spatial_streams must be 1 to 4");
    NS_ABORT_MSG_IF(c.spatialStreams > 1 && !htCapable,
                    "network.wifi.spatial_streams > 1 needs network.wifi.standard 80211n, 80211ac or 80211ax");
    c.shortGi = w["short_guard_interval"].as<bool>(c.shortGi);
    NS_ABORT_MSG_IF(c.shortGi && !htCapable,
                    "network.wifi.short_guard_interval true needs network.wifi.standard 80211n, 80211ac or 80211ax");
    if (auto q = w["mac_queue"])
    {
        c.macQueueMaxPackets = q["max_packets"].as<int>(c.macQueueMaxPackets);
        c.macQueueMaxDelayMs = q["max_delay_ms"].as<double>(c.macQueueMaxDelayMs);
        NS_ABORT_MSG_IF(q["max_packets"] && c.macQueueMaxPackets < 1, "network.wifi.mac_queue.max_packets must be >= 1");
        NS_ABORT_MSG_IF(q["max_delay_ms"] && c.macQueueMaxDelayMs <= 0, "network.wifi.mac_queue.max_delay_ms must be > 0");
    }
    c.errorModel = w["error_rate_model"].as<std::string>(c.errorModel);
    c.txPowerDbm = w["tx_power_dbm"].as<double>();
    c.retryLimit = (w["retry_limit"] && !w["retry_limit"].IsNull()) ? w["retry_limit"].as<int>() : -1;

    c.linkLogIntervalS = y["network"]["link_log_interval_s"].as<double>(c.linkLogIntervalS);

    if (auto ph = w["phy"])
    {
        c.rxNoiseFigureDb = ph["rx_noise_figure_db"].as<double>(c.rxNoiseFigureDb);
        c.preambleMinRssiDbm = ph["preamble_detection_min_rssi_dbm"].as<double>(c.preambleMinRssiDbm);
        c.preambleSnrDb = ph["preamble_detection_snr_db"].as<double>(c.preambleSnrDb);
        c.ccaEdDbm = ph["cca_ed_threshold_dbm"].as<double>(c.ccaEdDbm);
        c.rxSensDbm = ph["rx_sensitivity_dbm"].as<double>(c.rxSensDbm);
    }

    for (const auto& l : y["network"]["channel"]["loss"])
    {
        LossCfg lc;
        lc.type = l["type"].as<std::string>();
        auto need = [&](const char* key) {
            NS_ABORT_MSG_IF(!l[key], "network.channel.loss " << lc.type << " needs " << key);
            return l[key];
        };
        if (lc.type == "LogDistance")
        {
            lc.exponent = need("exponent").as<double>();
            lc.refDistance = need("ref_distance_m").as<double>();
            lc.refLoss = need("ref_loss_db").as<double>();
        }
        else if (lc.type == "CorrelatedShadowing")
        {
            lc.sigmaDb = need("sigma_db").as<double>();
            lc.decorrM = need("decorrelation_m").as<double>();
            lc.stream = need("stream").as<int64_t>();
            NS_ABORT_MSG_IF(lc.sigmaDb < 0, "network.channel.loss CorrelatedShadowing sigma_db must be >= 0");
            NS_ABORT_MSG_IF(lc.decorrM <= 0, "network.channel.loss CorrelatedShadowing decorrelation_m must be > 0");
            NS_ABORT_MSG_IF(lc.stream < 0, "network.channel.loss CorrelatedShadowing stream must be >= 0");
        }
        else if (lc.type == "Nakagami")
        {
            lc.m = need("m").as<double>();
            NS_ABORT_MSG_IF(lc.m < 0.5, "network.channel.loss Nakagami m must be >= 0.5");
        }
        else
        {
            NS_ABORT_MSG("unsupported network.channel.loss type '"
                         << lc.type << "' (supported: LogDistance, CorrelatedShadowing, Nakagami)");
        }
        c.loss.push_back(lc);
    }
    NS_ABORT_MSG_IF(y["network"]["channel"]["delay"].as<std::string>() != "ConstantSpeed",
                    "only ConstantSpeed delay supported");

    if (y["network"]["pose"] && y["network"]["pose"]["port"])
    {
        auto pz = y["network"]["pose"];
        NS_ABORT_MSG_IF(pz["transport"].as<std::string>() != "udp", "only udp pose transport");
        c.poseEnabled = true;
        c.poseAddr = pz["listen_addr"].as<std::string>("127.0.0.1");
        c.posePort = pz["port"].as<int>();
    }

    for (const auto& a : y["agents"])
    {
        // Explicit initial_position wins (static tests); otherwise spawn_pose xyz + antenna_offset, so a
        // flight config states where each vehicle starts only once.
        std::vector<double> p;
        if (a["initial_position"])
        {
            p = a["initial_position"].as<std::vector<double>>();
            NS_ABORT_MSG_IF(p.size() != 3, "initial_position needs 3 values");
        }
        else
        {
            NS_ABORT_MSG_IF(!a["spawn_pose"],
                            "agent " << a["name"].as<std::string>()
                                     << ": needs initial_position or spawn_pose");
            auto sp = a["spawn_pose"].as<std::vector<double>>();
            NS_ABORT_MSG_IF(sp.size() < 3, "spawn_pose needs at least x y z");
            std::vector<double> off{0.0, 0.0, 0.0};
            if (a["antenna_offset"])
            {
                off = a["antenna_offset"].as<std::vector<double>>();
                NS_ABORT_MSG_IF(off.size() != 3, "antenna_offset needs 3 values");
            }
            p = {sp[0] + off[0], sp[1] + off[1], sp[2] + off[2]};
        }
        c.agents.push_back({a["name"].as<std::string>(),
                            a["tap"].as<std::string>(),
                            Vector(p[0], p[1], p[2])});
    }
    NS_ABORT_MSG_IF(c.agents.empty(), "no agents configured");
    return c;
}

extern std::ofstream g_poseCsv;
extern std::ofstream g_rssiCsv;

// ---- time health ----
double g_maxLagMs = 0;
double g_sumLagMs = 0;
uint64_t g_lagSamples = 0;
std::ofstream g_lagCsv;

void
LagTick(Ptr<RealtimeSimulatorImpl> impl)
{
    double lagMs = (impl->RealtimeNow() - Simulator::Now()).GetSeconds() * 1e3;
    g_lagCsv << Simulator::Now().GetSeconds() << "," << lagMs << "\n";
    g_lagCsv.flush();
    g_rssiCsv.flush();
    if (g_poseCsv.is_open())
    {
        g_poseCsv.flush();
    }
    g_maxLagMs = std::max(g_maxLagMs, lagMs);
    g_sumLagMs += lagMs;
    ++g_lagSamples;
    Simulator::Schedule(Seconds(1), &LagTick, impl);
}

double WallNow();

// ---- RSSI trace ----
std::ofstream g_rssiCsv;

void
SnifferRx(uint32_t nodeId,
          Ptr<const Packet> pkt,
          uint16_t freq,
          WifiTxVector txv,
          MpduInfo mpdu,
          SignalNoiseDbm sn,
          uint16_t staId)
{
    g_rssiCsv << std::fixed << std::setprecision(6) << Simulator::Now().GetSeconds() << "," << nodeId
              << "," << sn.signal << "," << sn.noise << "," << pkt->GetSize() << ","
              << txv.GetMode().GetUniqueName() << "," << WallNow() << "\n";
}

// ---- propagation loss chain ----
// Built once here and handed to the channel, so the per-pair signal log below asks the very object ns-3 uses to attenuate
// frames: any model added to network.channel.loss (once the scenario builds it here) shows up in both.
// CorrelatedShadowing returns its stored per-pair value when nothing moved, so the log does not disturb it. Nakagami
// draws a new fading value on every call, so with Nakagami in the chain each logged value is one more independent draw
// (and consumes that model's random stream), not the value a particular frame saw.
Ptr<PropagationLossModel>
BuildLossChain(const Cfg& cfg)
{
    Ptr<PropagationLossModel> first;
    Ptr<PropagationLossModel> prev;
    for (const auto& l : cfg.loss)
    {
        Ptr<PropagationLossModel> m;
        if (l.type == "LogDistance")
        {
            m = CreateObject<LogDistancePropagationLossModel>();
            m->SetAttribute("Exponent", DoubleValue(l.exponent));          // n, dimensionless
            m->SetAttribute("ReferenceDistance", DoubleValue(l.refDistance)); // m
            m->SetAttribute("ReferenceLoss", DoubleValue(l.refLoss));      // dB
        }
        else if (l.type == "CorrelatedShadowing")
        {
            // Zero-mean log-normal shadowing per node pair, AR(1) in travelled distance (correlated-shadowing-loss-model.h)
            Ptr<CorrelatedShadowingLossModel> cs = CreateObject<CorrelatedShadowingLossModel>();
            cs->SetAttribute("SigmaDb", DoubleValue(l.sigmaDb));                // dB
            cs->SetAttribute("DecorrelationDistance", DoubleValue(l.decorrM)); // m
            cs->AssignStreams(l.stream); // fixed stream: same draws for the same YAML and ns-3 RngRun
            m = cs;
        }
        else // Nakagami: fast fading, power ~ Gamma(m, P/m), redrawn independently for every frame; same m at all distances
        {
            m = CreateObject<NakagamiPropagationLossModel>();
            m->SetAttribute("m0", DoubleValue(l.m)); // d < Distance1 (80 m default)
            m->SetAttribute("m1", DoubleValue(l.m)); // Distance1 <= d < Distance2 (200 m default)
            m->SetAttribute("m2", DoubleValue(l.m)); // d >= Distance2
        }
        if (!first)
        {
            first = m;
        }
        else
        {
            prev->SetNext(m);
        }
        prev = m;
    }
    return first;
}

// ---- per-pair signal strength ----
// For every ordered pair of agents, the power a frame sent by `tx` would arrive with at `rx` right now: the channel's own
// loss chain evaluated on the current ghost-node positions (which follow the pose feed). Independent of traffic, so it
// exists for pairs that never talk and follows any change of topology. below_floor = under the receiver's
// preamble-detection RSSI floor (no frame between the pair would be detected). Tx/Rx antenna gains are the ns-3
// defaults (0 dB) and are not applied.
std::ofstream g_pairCsv;

void
LinkLogTick(Ptr<PropagationLossModel> loss,
            NodeContainer nodes,
            std::vector<std::string> names,
            double txPowerDbm,
            double floorDbm,
            double intervalS)
{
    const double t = Simulator::Now().GetSeconds();
    for (uint32_t i = 0; i < nodes.GetN(); ++i)
    {
        Ptr<MobilityModel> a = nodes.Get(i)->GetObject<MobilityModel>();
        for (uint32_t j = 0; j < nodes.GetN(); ++j)
        {
            if (i == j)
            {
                continue;
            }
            Ptr<MobilityModel> b = nodes.Get(j)->GetObject<MobilityModel>();
            const double rssi = loss->CalcRxPower(txPowerDbm, a, b);
            g_pairCsv << std::fixed << std::setprecision(6) << t << "," << names[i] << "," << names[j] << ","
                      << std::setprecision(3) << a->GetDistanceFrom(b) << "," << rssi << ","
                      << (rssi < floorDbm ? 1 : 0) << "\n";
        }
    }
    g_pairCsv.flush();
    Simulator::Schedule(Seconds(intervalS), &LinkLogTick, loss, nodes, names, txPowerDbm, floorDbm, intervalS);
}

// ---- graceful shutdown: SIGTERM/SIGINT -> stop the simulation so logs and summary.json are written ----
std::atomic<bool> g_terminate{false};

void
OnSignal(int)
{
    g_terminate = true; // only set a flag; a watcher thread does the actual (non-signal-safe) stop
}

void
StopNow()
{
    Simulator::Stop();
}

// ---- live pose feed (simulator -> ns-3) ----
// A listener thread receives UDP poses and may ONLY call Simulator::ScheduleWithContext
// (thread-safe in RealtimeSimulatorImpl); every ns-3 object is touched in the event.
struct PoseRec
{
    uint64_t seq;
    double tSim;
    double tWallSend;
    double tWallRecv;
    Vector pos;
};

std::ofstream g_poseCsv;
uint64_t g_poseApplied = 0;
std::atomic<uint64_t> g_poseDatagrams{0};
std::atomic<uint64_t> g_poseBadDatagrams{0};
double g_maxPoseStaleMs = 0;

double
WallNow()
{
    using namespace std::chrono;
    return duration<double>(system_clock::now().time_since_epoch()).count();
}

// Runs on the simulator thread. Receives a node ID (plain integer), never a Ptr: ns-3's Ptr
// reference counts are not atomic, so a Ptr copied on the listener thread races with the
// simulator thread (observed as heap corruption at shutdown).
void
ApplyPose(uint32_t nodeId, PoseRec r)
{
    Ptr<Node> node = NodeList::GetNode(nodeId);
    node->GetObject<MobilityModel>()->SetPosition(r.pos);
    double staleMs = (WallNow() - r.tWallSend) * 1e3; // sim-side send -> applied in ns-3
    g_maxPoseStaleMs = std::max(g_maxPoseStaleMs, staleMs);
    ++g_poseApplied;
    g_poseCsv << std::fixed << std::setprecision(6) << Simulator::Now().GetSeconds() << ","
              << node->GetId() << "," << r.seq << "," << r.tSim << "," << r.pos.x << ","
              << r.pos.y << "," << r.pos.z << "," << std::setprecision(3) << staleMs << ","
              << std::setprecision(6) << WallNow() << "\n";
}

void
PoseListener(const Cfg& cfg, std::vector<uint32_t> nodeIds, std::atomic<bool>& stop)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    NS_ABORT_MSG_IF(fd < 0, "pose socket");
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(cfg.posePort);
    NS_ABORT_MSG_IF(inet_pton(AF_INET, cfg.poseAddr.c_str(), &addr.sin_addr) != 1, "pose addr");
    NS_ABORT_MSG_IF(bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0,
                    "cannot bind pose socket " << cfg.poseAddr << ":" << cfg.posePort);
    timeval tv{0, 200000}; // wake to check the stop flag
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    std::map<std::string, uint32_t> byName;
    for (uint32_t i = 0; i < cfg.agents.size(); ++i)
    {
        byName[cfg.agents[i].name] = i;
    }
    char buf[4096];
    while (!stop)
    {
        ssize_t n = recv(fd, buf, sizeof(buf) - 1, 0);
        if (n <= 0)
        {
            continue;
        }
        double tRecv = WallNow();
        ++g_poseDatagrams;
        try
        {
            YAML::Node j = YAML::Load(std::string(buf, n)); // JSON is valid YAML flow syntax
            uint64_t seq = j["seq"].as<uint64_t>();
            double tSim = j["t_sim"].as<double>();
            double tSend = j["t_wall"].as<double>();
            for (const auto& kv : j["agents"])
            {
                auto it = byName.find(kv.first.as<std::string>());
                if (it == byName.end())
                {
                    continue;
                }
                auto p = kv.second.as<std::vector<double>>();
                PoseRec r{seq, tSim, tSend, tRecv, Vector(p.at(0), p.at(1), p.at(2))};
                const uint32_t nodeId = nodeIds.at(it->second); // plain integer only: no ns-3 objects here
                Simulator::ScheduleWithContext(nodeId, Seconds(0), &ApplyPose, nodeId, r);
            }
        }
        catch (const std::exception&)
        {
            ++g_poseBadDatagrams;
        }
    }
    close(fd);
}

} // namespace

int
main(int argc, char* argv[])
{
    // Hand-parsed: ns-3's CommandLine reads strings with operator>> and so
    // truncates any path containing a space.
    std::string configPath;
    std::string logDirOverride;
    double durationOverride = -1;
    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        auto val = [&](const std::string& key, std::string& out) {
            if (a.rfind(key + "=", 0) == 0)
            {
                out = a.substr(key.size() + 1);
                return true;
            }
            if (a == key && i + 1 < argc)
            {
                out = argv[++i];
                return true;
            }
            return false;
        };
        std::string dur;
        if (!val("--config", configPath) && !val("--log-dir", logDirOverride) &&
            val("--duration", dur))
        {
            durationOverride = std::stod(dur);
        }
    }
    NS_ABORT_MSG_IF(configPath.empty(),
                    "usage: wifi_adhoc_tap --config=<yaml> [--log-dir=<dir>] [--duration=<s>]");

    Cfg cfg = LoadConfig(configPath);
    if (!logDirOverride.empty())
    {
        cfg.logDir = logDirOverride;
    }
    if (durationOverride > 0)
    {
        cfg.durationS = durationOverride;
    }
    std::filesystem::create_directories(cfg.logDir);
    std::filesystem::copy_file(configPath,
                               cfg.logDir + "/experiment.yaml",
                               std::filesystem::copy_options::overwrite_existing);

    // Real packets cross this simulator: real-time scheduler + checksums are mandatory.
    GlobalValue::Bind("SimulatorImplementationType", StringValue("ns3::RealtimeSimulatorImpl"));
    GlobalValue::Bind("ChecksumEnabled", BooleanValue(true));
    Config::SetDefault("ns3::RealtimeSimulatorImpl::SynchronizationMode", StringValue(cfg.syncMode));
    Config::SetDefault("ns3::RealtimeSimulatorImpl::HardLimit",
                       TimeValue(Seconds(cfg.hardLimitS)));
    if (cfg.retryLimit >= 0)
    {
        Config::SetDefault("ns3::WifiRemoteStationManager::MaxSsrc", UintegerValue(cfg.retryLimit));
        Config::SetDefault("ns3::WifiRemoteStationManager::MaxSlrc", UintegerValue(cfg.retryLimit));
    }
    // MAC transmit queue (per access category). A full queue drops new frames; a frame older than MaxDelay is dropped
    // at dequeue. Both bound the extra latency the radio adds under load. Must be set before the devices are created.
    if (cfg.macQueueMaxPackets > 0)
    {
        Config::SetDefault("ns3::WifiMacQueue::MaxSize",
                           QueueSizeValue(QueueSize(std::to_string(cfg.macQueueMaxPackets) + "p"))); // packets
    }
    if (cfg.macQueueMaxDelayMs > 0)
    {
        Config::SetDefault("ns3::WifiMacQueue::MaxDelay", TimeValue(MilliSeconds(cfg.macQueueMaxDelayMs))); // ms
    }
    // Short (400 ns) guard interval for HT and VHT rates; HE rates (80211ax) use HeConfiguration::GuardInterval instead,
    // which is left at its default. Only offered when the standard supports HT (checked in LoadConfig).
    if (cfg.shortGi)
    {
        Config::SetDefault("ns3::HtConfiguration::ShortGuardIntervalSupported", BooleanValue(true));
    }

    const uint32_t n = cfg.agents.size();
    NodeContainer ghosts;
    ghosts.Create(n);

    // ONE shared channel object for all agents (shared medium).
    YansWifiChannelHelper channel;
    channel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
    Ptr<YansWifiChannel> yansChannel = channel.Create();
    Ptr<PropagationLossModel> lossChain = BuildLossChain(cfg);
    yansChannel->SetPropagationLossModel(lossChain);
    YansWifiPhyHelper phy;
    phy.SetChannel(yansChannel);
    phy.Set("TxPowerStart", DoubleValue(cfg.txPowerDbm));
    phy.Set("TxPowerEnd", DoubleValue(cfg.txPowerDbm));
    phy.SetErrorRateModel("ns3::" + cfg.errorModel + "ErrorRateModel");
    phy.Set("RxNoiseFigure", DoubleValue(cfg.rxNoiseFigureDb));
    phy.Set("CcaEdThreshold", DoubleValue(cfg.ccaEdDbm));
    phy.Set("RxSensitivity", DoubleValue(cfg.rxSensDbm));
    phy.SetPcapDataLinkType(WifiPhyHelper::DLT_IEEE802_11_RADIO);
    // WifiPhy::ChannelSettings {channel number, width (MHz), band, primary-20 index}; 0 for number or width selects the
    // standard's default in the band. Left unset for plain 80211a (the ns-3 default, 5 GHz channel 36, 20 MHz).
    if (cfg.standard != "80211a" || cfg.channelNumber != 0 || cfg.channelWidthMhz != 0)
    {
        phy.Set("ChannelSettings",
                StringValue("{" + std::to_string(cfg.channelNumber) + ", " + std::to_string(cfg.channelWidthMhz) +
                            ", BAND_" + cfg.band + ", 0}"));
    }
    // Spatial streams: as many antennas as streams. ns-3 models MIMO without a channel matrix; with an AWGN error model
    // a frame using fewer streams than receive antennas gets an SNR gain of antennas/streams (InterferenceHelper).
    if (cfg.spatialStreams != 1)
    {
        phy.Set("Antennas", UintegerValue(cfg.spatialStreams));
        phy.Set("MaxSupportedTxSpatialStreams", UintegerValue(cfg.spatialStreams));
        phy.Set("MaxSupportedRxSpatialStreams", UintegerValue(cfg.spatialStreams));
    }

    WifiHelper wifi;
    wifi.SetStandard(StandardOf(cfg.standard));
    if (cfg.rateManager == "ConstantRate")
    {
        wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                     "DataMode",
                                     StringValue(cfg.dataMode),
                                     "ControlMode",
                                     StringValue(cfg.ctrlMode));
    }
    else
    {
        // Minstrel (non-HT) or Minstrel-HT: sampling-based rate adaptation with ns-3 3.48 default parameters
        wifi.SetRemoteStationManager("ns3::" + cfg.rateManager + "WifiManager");
    }
    phy.SetPreambleDetectionModel("ns3::ThresholdPreambleDetectionModel",
                                  "Threshold",
                                  DoubleValue(cfg.preambleSnrDb),
                                  "MinimumRssi",
                                  DoubleValue(cfg.preambleMinRssiDbm));
    WifiMacHelper mac;
    mac.SetType("ns3::AdhocWifiMac");
    NetDeviceContainer devs = wifi.Install(phy, mac, ghosts);

    Ptr<ListPositionAllocator> alloc = CreateObject<ListPositionAllocator>();
    for (const auto& a : cfg.agents)
    {
        alloc->Add(a.position);
    }
    MobilityHelper mob;
    mob.SetPositionAllocator(alloc);
    mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mob.Install(ghosts);

    // Ghost nodes get NO internet stack; IPs live on the Linux side (radio0).
    // One TapBridge per node, UseLocal (Wi-Fi devices cannot be promiscuous).
    TapBridgeHelper tap;
    tap.SetAttribute("Mode", StringValue("UseLocal"));
    for (uint32_t i = 0; i < n; ++i)
    {
        tap.SetAttribute("DeviceName", StringValue(cfg.agents[i].tap));
        tap.Install(ghosts.Get(i), devs.Get(i));
    }

    phy.EnablePcap(cfg.logDir + "/wifi", devs);

    g_rssiCsv.open(cfg.logDir + "/rssi.csv");
    g_rssiCsv << "t_s,rx_node,signal_dbm,noise_dbm,bytes,mode,t_wall_s\n";
    for (uint32_t i = 0; i < n; ++i)
    {
        std::ostringstream path;
        path << "/NodeList/" << ghosts.Get(i)->GetId()
             << "/DeviceList/0/$ns3::WifiNetDevice/Phys/0/MonitorSnifferRx";
        Config::ConnectWithoutContext(
            path.str(),
            MakeBoundCallback(&SnifferRx, ghosts.Get(i)->GetId()));
    }

    if (cfg.linkLogIntervalS > 0)
    {
        g_pairCsv.open(cfg.logDir + "/pair_rssi.csv");
        g_pairCsv << "t_s,tx,rx,distance_m,rssi_dbm,below_floor\n";
        std::vector<std::string> names;
        for (const auto& a : cfg.agents)
        {
            names.push_back(a.name);
        }
        Simulator::Schedule(Seconds(0),
                            &LinkLogTick,
                            lossChain,
                            ghosts,
                            names,
                            cfg.txPowerDbm,
                            cfg.preambleMinRssiDbm,
                            cfg.linkLogIntervalS);
    }

    g_lagCsv.open(cfg.logDir + "/lag.csv");
    g_lagCsv << "t_s,lag_ms\n";
    Ptr<RealtimeSimulatorImpl> rt = DynamicCast<RealtimeSimulatorImpl>(Simulator::GetImplementation());
    NS_ABORT_MSG_IF(!rt, "RealtimeSimulatorImpl not active");
    Simulator::Schedule(Seconds(1), &LagTick, rt);

    std::atomic<bool> stopPose{false};
    std::thread poseThread;
    if (cfg.poseEnabled)
    {
        g_poseCsv.open(cfg.logDir + "/pose_applied.csv");
        g_poseCsv << "t_ns3_s,node,seq,t_sim_s,x,y,z,stale_ms,t_wall_apply_s\n";
        std::vector<uint32_t> nodeIds;
        for (uint32_t i = 0; i < n; ++i)
        {
            nodeIds.push_back(ghosts.Get(i)->GetId());
        }
        poseThread = std::thread(PoseListener, std::cref(cfg), nodeIds, std::ref(stopPose));
    }

    std::signal(SIGTERM, OnSignal);
    std::signal(SIGINT, OnSignal);
    std::atomic<bool> stopWatch{false};
    std::thread watcher([&]() {
        while (!stopWatch && !g_terminate)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        if (g_terminate)
        {
            Simulator::ScheduleWithContext(0, Seconds(0), &StopNow); // plain function, no ns-3 objects
        }
    });

    Simulator::Stop(Seconds(cfg.durationS));
    Simulator::Run();
    stopWatch = true;
    watcher.join();
    stopPose = true;
    if (poseThread.joinable())
    {
        poseThread.join();
    }
    Simulator::Destroy();
    g_poseCsv.close();

    g_lagCsv.close();
    g_rssiCsv.close();
    g_pairCsv.close();

    bool lagValid = g_maxLagMs <= cfg.maxLagMs;
    std::ofstream sum(cfg.logDir + "/summary.json");
    sum << std::fixed << std::setprecision(3) << "{\n"
        << "  \"experiment\": \"" << cfg.name << "\",\n"
        << "  \"duration_s\": " << cfg.durationS << ",\n"
        << "  \"agents\": " << n << ",\n"
        << "  \"wifi_standard\": \"" << cfg.standard << "\",\n"
        << "  \"wifi_band\": \"" << cfg.band << "\",\n"
        << "  \"wifi_data_mode\": \"" << cfg.dataMode << "\",\n"
        << "  \"wifi_rate_manager\": \"" << cfg.rateManager << "\",\n"
        << "  \"ns3_max_lag_ms\": " << g_maxLagMs << ",\n"
        << "  \"ns3_mean_lag_ms\": " << (g_lagSamples ? g_sumLagMs / g_lagSamples : 0) << ",\n"
        << "  \"max_lag_limit_ms\": " << cfg.maxLagMs << ",\n"
        << "  \"pose_datagrams\": " << g_poseDatagrams << ",\n"
        << "  \"pose_bad_datagrams\": " << g_poseBadDatagrams << ",\n"
        << "  \"pose_applied\": " << g_poseApplied << ",\n"
        << "  \"pose_max_stale_ms\": " << g_maxPoseStaleMs << ",\n"
        << "  \"valid_ns3_lag\": " << (lagValid ? "true" : "false") << "\n}\n";
    std::cout << "run " << (lagValid ? "VALID" : "INVALID (ns-3 lag over limit)")
              << ", max lag " << g_maxLagMs << " ms, logs: " << cfg.logDir << std::endl;
    return 0;
}
