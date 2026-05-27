/*
 * Master Simulation File: master-simulation.cc
 * Integrates all controllers and queue disciplines for flexible scenario selection.
 */

#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/applications-module.h"
#include "ns3/traffic-control-module.h"
#include "ns3/flow-monitor-module.h"

// Project headers
#include "simulation-config.h"
#include "utils.h"
#include "tx-time-tag.h"
#include "udp-cbr-app.h"
#include "queue-disc-helpers.h"
#include "classful-tbf-queue-disc.h"
#include "rsvp-like-controller.h"
#include "adaptive-reservation-controller.h"

#include <iostream>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("MasterSimulation");

// Global variables for timestamp tracking
std::map<uint64_t, ns3::Time> g_enqueueTimestamps;

// Per-packet delay storage for real percentile computation (populated by CloudSinkRxCallback)
// Keyed by destination port; each entry is a vector of end-to-end delays (seconds)
std::map<uint16_t, std::vector<double>> g_perPacketDelays;

// Sink-side Rx callback: reads TxTimeTag to measure real per-packet end-to-end delay.
// This replaces the previous approach of replicating FlowMonitor's mean delay, which
// made P50==P95==P99==mean—scientifically indefensible for tail-latency analysis.
static void CloudSinkRxCallback(uint16_t port, Ptr<const Packet> packet, const Address& from)
{
  TxTimeTag tag;
  if (packet->PeekPacketTag(tag))
  {
    double delaySec = (Simulator::Now() - tag.GetTime()).GetSeconds();
    g_perPacketDelays[port].push_back(delaySec);
  }
}

// Static callback function for RSVP admission control
static void VoiceAdmissionCallback(Ptr<Application> app, uint32_t flowId, AdmissionResult result, uint32_t allocated)
{
  Ptr<UdpCbrApp> cbr = app->GetObject<UdpCbrApp>();
  if (result == AdmissionResult::ADMITTED) {
    NS_LOG_INFO("[RSVP] Voice flow " << flowId << " ADMITTED: " << allocated << " kbps");
  } else if (result == AdmissionResult::ADMITTED_REDUCED) {
    NS_LOG_WARN("[RSVP] Voice flow " << flowId << " ADMITTED_REDUCED: " << allocated << " kbps");
    if (cbr) cbr->SetRate(DataRate(std::to_string(allocated) + "kbps"));
  } else {
    NS_LOG_ERROR("[RSVP] Voice flow " << flowId << " REJECTED!");
    if (cbr) { cbr->SetRate(DataRate("0bps")); cbr->SetAdmitted(false); }
  }
}

// Time-series logging function
void LogTimeSeries()
{
  if (!g_timeSeries.is_open()) return;

  g_timeSeries << std::fixed << std::setprecision(6) << g_scenarioStr << "," << g_seed << "," << g_run << "," << Simulator::Now().GetSeconds();

  for (size_t i = 0; i < g_classfulQDs.size(); ++i)
  {
    Ptr<ClassfulTbfQueueDisc> c = g_classfulQDs[i];
    if (c)
    {
      uint32_t qd = c->GetNPackets();
      double bandwidth = 0.0;
      for (uint32_t band = 0; band < 4; ++band)
      {
        bandwidth += c->GetBandRate(band).GetBitRate() / 1000.0;
      }
      uint32_t backlog = c->GetNBytes(0);
      uint64_t drops = c->GetTotalDrops(0);
      g_timeSeries << "," << qd << "," << static_cast<uint32_t>(bandwidth) << "," << backlog << "," << drops;
    }
  }

  g_timeSeries << "\n";
  g_timeSeries.flush();
  Simulator::Schedule(Seconds(1.0), &LogTimeSeries);
}

// Main simulation function
int main(int argc, char* argv[])
{
  std::cerr << "DEBUG: main() started" << std::endl;

  // ===== Topology configuration (now configurable via CLI) =====
  uint32_t numEdges = 4;  // Default: 4 edge nodes
  uint32_t numFogs  = 2;  // Default: 2 fog nodes
  // NOTE: NUM_EDGES / NUM_FOGS aliases are set AFTER cmd.Parse() — see below

  // ===== CLI =====
  std::string scenarioStr = "Hybrid";
  double simTime = 60.0;
  uint32_t seed = 1;
  uint32_t run = 1;

  std::string tbfRate = "2Mbps";
  double tbfBurstTimeSec = 0.1;
  uint32_t mtuBytes = 1500;

  std::string edgeQMax = "10000p";
  std::string fogQMax  = "10000p";

  std::string outDir = ".";
  std::string csvName = "master_results.csv";

  // IntServ reservation defaults (kbps)
  // NOTE: These are AGGREGATE totals divided across all edges.
  // Must cover actual per-edge traffic rates × numEdges.
  // Voice=64kbps/edge, Video=500kbps/edge(ON/OFF), BG=500kbps/edge(ON/OFF)
  uint32_t efReserveKbps = 600;   // Was 100 — must cover 64*numEdges with headroom
  uint32_t afReserveKbps = 2400;  // Was 200 — must cover video ON rate * numEdges * 50% duty
  uint32_t bgRateKbps = 2000;

  // Adaptive controller defaults
  uint32_t adaptiveStepKbps = 64;  // Minimum EF rate for voice traffic
  double adaptiveSampleInterval = 0.1;
  uint32_t adaptiveMaxEfKbps = 800;       // allow more EF headroom
  double adaptiveEfDelayTargetMs = 150.0;  // Realistic delay target for voice QoS (150ms)

  // Traffic timing and burstiness
  double appStartJitter = 0.5; // seconds
  double videoOnMean = 1.0;    // seconds
  double videoOffMean = 1.0;   // seconds
  uint32_t videoRateKbps = 500; // Video ON rate (kbps) - separate from bgRateKbps

  // Adaptive Multi-Queue defaults
  bool enableAdaptiveMQ = false;
  uint32_t mqTotalBytes = 65536;
  double mqMinEfShare = 0.25;
  double mqRebalanceInterval = 1.0;
  
  // Objective 7: AQM toggle
  bool enableAQM = false;  // Enable RED/WRED for congestion avoidance
  std::string aqmMode = "none";  // "none", "red", "wred"
  
  // Objective 8: Trace filtering and sampling
  std::string traceFilter = "all";  // "all", "ef", "af", "be", "none"
  uint32_t traceSampleRate = 1;  // Sample every Nth packet (1 = all, 10 = 10%, etc.)
  uint32_t traceVerbosity = 1;   // 0=quiet, 1=normal, 2=verbose

  // Traffic pattern: CBR (default), VBR (exponential), Poisson
  std::string trafficPatternStr = "CBR";
  
  // Adaptive Rate Controller logging
  bool enableAdaptiveRateLogging = false;

  CommandLine cmd(__FILE__);
  cmd.AddValue("scenario", "Baseline | DiffServ | IntServLite | Hybrid | PIOnly", scenarioStr);
  cmd.AddValue("numEdges", "Number of edge nodes (1-32)", numEdges);
  cmd.AddValue("numFogs", "Number of fog nodes (1-16)", numFogs);
  cmd.AddValue("time", "Simulation time (s)", simTime);
  cmd.AddValue("seed", "RNG seed", seed);
  cmd.AddValue("run", "RNG run", run);
  cmd.AddValue("tbfRate", "TBF policing rate (IntServLite/Hybrid)", tbfRate);
  cmd.AddValue("tbfBurstTime", "TBF burst time (sec)", tbfBurstTimeSec);
  cmd.AddValue("edgeQMax", "Edge TBF max size", edgeQMax);
  cmd.AddValue("fogQMax", "Fog PfifoFast max size", fogQMax);
  cmd.AddValue("efReserveKbps", "EF reservation (kbps)", efReserveKbps);
  cmd.AddValue("afReserveKbps", "AF41 reservation (kbps)", afReserveKbps);
  cmd.AddValue("bgRateKbps", "Background rate (kbps)", bgRateKbps);
  cmd.AddValue("adaptiveStepKbps", "Adaptive EF step size (kbps)", adaptiveStepKbps);
  cmd.AddValue("adaptiveSampleInterval", "Adaptive sampling interval (s)", adaptiveSampleInterval);
  cmd.AddValue("adaptiveMaxEfKbps", "Adaptive EF max (kbps)", adaptiveMaxEfKbps);
  cmd.AddValue("adaptiveEfDelayTargetMs", "Target mean EF delay (ms)", adaptiveEfDelayTargetMs);
  cmd.AddValue("appStartJitter", "Uniform jitter added to app start times (s)", appStartJitter);
  cmd.AddValue("videoOnMean", "Mean ON time for video (s)", videoOnMean);
  cmd.AddValue("videoOffMean", "Mean OFF time for video (s)", videoOffMean);
  cmd.AddValue("videoRateKbps", "Video ON rate (kbps)", videoRateKbps);

  // Adaptive Multi-Queue
  cmd.AddValue("enableAdaptiveMQ", "Enable adaptive multi-queue policy (true/false)", enableAdaptiveMQ);
  cmd.AddValue("mqTotalBytes", "Total bytes across MQ queues", mqTotalBytes);
  cmd.AddValue("mqMinEfShare", "Minimum EF fraction (0..1)", mqMinEfShare);
  cmd.AddValue("mqRebalanceInterval", "MQ rebalance interval (s)", mqRebalanceInterval);
  
  // Objective 7: Comparative baselines (AQM toggle)
  cmd.AddValue("enableAQM", "Enable Active Queue Management (RED/WRED)", enableAQM);
  cmd.AddValue("aqmMode", "AQM mode: none|red|wred", aqmMode);
  
  // Objective 8: Trace control
  cmd.AddValue("traceFilter", "Trace filter: all|ef|af|be|none", traceFilter);
  cmd.AddValue("traceSampleRate", "Sample every Nth packet (1=all, 10=10%)", traceSampleRate);
  cmd.AddValue("traceVerbosity", "Trace verbosity: 0=quiet, 1=normal, 2=verbose", traceVerbosity);
  
  // Traffic pattern
  cmd.AddValue("trafficPattern", "Traffic pattern: CBR|VBR|Poisson", trafficPatternStr);
  
  // Adaptive Rate Controller logging
  cmd.AddValue("enableAdaptiveRateLogging", "Enable CSV logging of Adaptive Rate Controller", enableAdaptiveRateLogging);
  
  // Tracing
  bool enableTracing = false;
  cmd.AddValue("enableTracing", "Enable packet-level tracing (enqueue/dequeue/drop/app send)", enableTracing);
  
  // PCAP capture control
  bool enablePcap = true;
  cmd.AddValue("enablePcap", "Enable PCAP packet capture files", enablePcap);
  
  // DSCP classification control
  bool dscpPortFallback = true;  // Default: enable port fallback for unmarked packets
  cmd.AddValue("dscpPortFallback", "Enable port-based fallback when DSCP=0 (disable for strict DiffServ)", dscpPortFallback);

  cmd.AddValue("outDir", "Output directory for pcaps/xml/csv", outDir);
  cmd.AddValue("csv", "CSV filename", csvName);
  std::cerr << "[MAIN] BEFORE Parse: argc=" << argc << "\n" << std::flush;
  for (int i = 0; i < argc; i++)
  {
    std::cerr << "  argv[" << i << "]=" << argv[i] << "\n" << std::flush;
  }
  cmd.Parse(argc, argv);
  std::cerr << "[MAIN] AFTER Parse: enableTracing=" << (enableTracing ? "true" : "false") << "\n" << std::flush;
  std::cerr << "[MAIN] AFTER Parse: enableAdaptiveRateLogging=" << (enableAdaptiveRateLogging ? "true" : "false") << "\n" << std::flush;
  
  // Propagate CLI flags to globals (done once, here)
  g_enableTracing = enableTracing;

  // ===== Set topology aliases AFTER cmd.Parse() so CLI values are used =====
  const uint32_t NUM_EDGES = numEdges;
  const uint32_t NUM_FOGS  = numFogs;
  g_numEdges = NUM_EDGES;
  g_numFogs  = NUM_FOGS;

  std::cerr << "[MAIN] CLI: enableTracing=" << (enableTracing ? "1" : "0") << " g_enableTracing=" << (g_enableTracing ? "1" : "0") << "\n" << std::flush;
  
  // Propagate Objective 7 & 8 settings to globals
  g_aqmMode = aqmMode;
  g_enableAQM = enableAQM;
  g_traceFilter = traceFilter;
  g_traceSampleRate = traceSampleRate;
  g_traceVerbosity = traceVerbosity;
  
  // Set run metadata globals for CSV reproducibility (used by trace callbacks)
  g_scenarioStr = scenarioStr;
  g_seed = seed;
  g_run = run;

  // Enable logging for debugging
  LogComponentEnable("AdaptiveReservationController", LOG_LEVEL_INFO);
  g_enableDscpPortFallback = dscpPortFallback;
  g_outDir = outDir;
  
  // Parse traffic pattern
  if (trafficPatternStr == "VBR" || trafficPatternStr == "vbr")
  {
    g_trafficPattern = TrafficPattern::VBR;
    std::cerr << "[MAIN] Traffic pattern: VBR (exponential inter-arrival)\n" << std::flush;
  }
  else if (trafficPatternStr == "Poisson" || trafficPatternStr == "poisson")
  {
    g_trafficPattern = TrafficPattern::Poisson;
    std::cerr << "[MAIN] Traffic pattern: Poisson\n" << std::flush;
  }
  else
  {
    g_trafficPattern = TrafficPattern::CBR;
    std::cerr << "[MAIN] Traffic pattern: CBR (constant bit rate)\n" << std::flush;
  }
  
  // Setup Adaptive Rate Controller logging
  g_adaptiveRateLoggingEnabled = enableAdaptiveRateLogging;
  
  std::cerr << "[MAIN] Trace filter: " << g_traceFilter << ", sampleRate: " << g_traceSampleRate 
            << ", verbosity: " << g_traceVerbosity << "\n" << std::flush;
  std::cerr << "[MAIN] AQM mode: " << g_aqmMode << ", enabled: " << (g_enableAQM ? "yes" : "no") << "\n" << std::flush;
  std::cerr << "[MAIN] DSCP port fallback: " << (g_enableDscpPortFallback ? "enabled" : "disabled (strict DiffServ)") << "\n" << std::flush;

  // ===== Configuration Validation using SimulationConfig =====
  SimulationConfig config;
  config.scenario = scenarioStr;
  config.numEdges = numEdges;
  config.numFogs = numFogs;
  config.simTime = simTime;
  config.seed = seed;
  config.run = run;
  config.efReserveKbps = efReserveKbps;
  config.afReserveKbps = afReserveKbps;
  config.bgRateKbps = bgRateKbps;
  config.tbfRate = tbfRate;
  config.tbfBurstTimeSec = tbfBurstTimeSec;
  config.edgeQMax = edgeQMax;
  config.fogQMax = fogQMax;
  config.enableAdaptiveMQ = enableAdaptiveMQ;
  config.mqTotalBytes = mqTotalBytes;
  config.mqMinEfShare = mqMinEfShare;
  config.mqRebalanceInterval = mqRebalanceInterval;
  config.enableTracing = enableTracing;
  config.traceFilter = traceFilter;
  config.traceSampleRate = traceSampleRate;
  config.traceVerbosity = traceVerbosity;
  config.dscpPortFallback = dscpPortFallback;
  config.enableAQM = enableAQM;
  config.aqmMode = aqmMode;
  config.outDir = outDir;
  config.csvName = csvName;
  
  // Validate configuration
  std::string validationErrors = config.Validate();
  if (!validationErrors.empty())
  {
    std::cerr << "\n===== CONFIGURATION VALIDATION =====\n";
    std::cerr << validationErrors;
    // Warnings don't cause exit, but errors do (lines starting with "ERROR")
    if (validationErrors.find("ERROR") != std::string::npos ||
        (validationErrors.find("numEdges") != std::string::npos && validationErrors.find("must be") != std::string::npos) ||
        (validationErrors.find("numFogs") != std::string::npos && validationErrors.find("must be") != std::string::npos) ||
        validationErrors.find("Invalid") != std::string::npos)
    {
      std::cerr << "Exiting due to configuration errors.\n";
      return 1;
    }
    std::cerr << "=====================================\n\n";
  }
  config.Print();
  
  std::cerr << "[MAIN] Topology: " << numEdges << " edges, " << numFogs << " fogs\n" << std::flush;

  Scenario scenario = Scenario::Hybrid;
  if (scenarioStr == "Baseline") scenario = Scenario::Baseline;
  else if (scenarioStr == "DiffServ") scenario = Scenario::DiffServ;
  else if (scenarioStr == "IntServLite") scenario = Scenario::IntServLite;
  else if (scenarioStr == "Hybrid") scenario = Scenario::Hybrid;
  else if (scenarioStr == "PIOnly") scenario = Scenario::PIOnly;
  else NS_FATAL_ERROR("Invalid scenario: " << scenarioStr);

  RngSeedManager::SetSeed(seed);
  RngSeedManager::SetRun(run);

  // ===== Basic configuration validation =====
  const DataRate edgeLinkRate("10Mbps");
  DataRate tbfDataRate(tbfRate);
  uint32_t sumKbps = efReserveKbps + afReserveKbps + bgRateKbps;
  if (static_cast<uint64_t>(sumKbps) * 1000ULL > tbfDataRate.GetBitRate())
  {
    NS_LOG_WARN("Offered EF+AF+BG exceeds TBF rate " << tbfRate << "; proceeding but expect drops");
  }
  if (static_cast<uint64_t>(sumKbps) * 1000ULL > edgeLinkRate.GetBitRate())
  {
    NS_LOG_WARN("Offered EF+AF+BG exceeds edge link 10Mbps; proceeding but expect drops");
  }

  // ===== Nodes =====
  NodeContainer edges; edges.Create(NUM_EDGES);
  NodeContainer fogs;  fogs.Create(NUM_FOGS);
  Ptr<Node> cloud = CreateObject<Node>();

  // ===== Internet stack =====
  InternetStackHelper internet;
  internet.Install(edges);
  internet.Install(fogs);
  internet.Install(cloud);

  // ===== LOCKED links =====
  PointToPointHelper edgeFog;
  edgeFog.SetDeviceAttribute("DataRate", StringValue("10Mbps"));
  edgeFog.SetChannelAttribute("Delay", StringValue("2ms"));

  PointToPointHelper fogCloud;
  fogCloud.SetDeviceAttribute("DataRate", StringValue("2Mbps"));  // Increased to handle QoS reservations
  fogCloud.SetChannelAttribute("Delay", StringValue("5ms"));

  // ===== Devices =====
  std::vector<NetDeviceContainer> edgeFogDevs(NUM_EDGES);
  for (uint32_t i = 0; i < NUM_EDGES; ++i)
  {
    edgeFogDevs[i] = edgeFog.Install(edges.Get(i), fogs.Get(i % NUM_FOGS));
  }

  std::vector<NetDeviceContainer> fogCloudDevs(NUM_FOGS);
  for (uint32_t f = 0; f < NUM_FOGS; ++f)
  {
    fogCloudDevs[f] = fogCloud.Install(fogs.Get(f), cloud);
  }

  // ===== Addressing (automatic subnet allocation) =====
  // Each edge-fog link: 10.1.x.y/30 (x = i/64, y = (i%64)*4)
  // Each fog-cloud link: 10.2.x.y/30 (x = f/64, y = (f%64)*4)
  Ipv4AddressHelper addr;

  for (uint32_t i = 0; i < NUM_EDGES; ++i)
  {
    std::ostringstream base;
    base << "10.1." << (i / 64) << "." << ((i % 64) * 4);
    addr.SetBase(base.str().c_str(), "255.255.255.252");  // /30 for point-to-point
    addr.Assign(edgeFogDevs[i]);
  }
  for (uint32_t f = 0; f < NUM_FOGS; ++f)
  {
    std::ostringstream base;
    base << "10.2." << (f / 64) << "." << ((f % 64) * 4);
    addr.SetBase(base.str().c_str(), "255.255.255.252");  // /30 for point-to-point
    addr.Assign(fogCloudDevs[f]);
  }

  Ipv4GlobalRoutingHelper::PopulateRoutingTables();

  // Connect per-hop delay tracer on fog-side devices (MacRx)
  for (uint32_t i = 0; i < NUM_EDGES; ++i)
  {
    Ptr<NetDevice> fogSide = edgeFogDevs[i].Get(1); // device on fog side
    fogSide->TraceConnectWithoutContext("MacRx", MakeCallback(&EdgeFogRxTracer));
  }

  // Cloud IP from fogCloudDevs[0] (cloud side is index 1)
  Ptr<Ipv4> cloudIpv4 = cloud->GetObject<Ipv4>();
  uint32_t ifIndex = cloudIpv4->GetInterfaceForDevice(fogCloudDevs[0].Get(1));
  NS_ABORT_MSG_IF(ifIndex == static_cast<uint32_t>(-1), "Cloud interface not found");
  Ipv4Address cloudIp = cloudIpv4->GetAddress(ifIndex, 0).GetLocal();

  // ===== Sinks on cloud (4 classes) =====
  PacketSinkHelper udpSink("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), 0));
  PacketSinkHelper tcpSink("ns3::TcpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), 0));

  // Voice (EF) sink - Port 5000
  udpSink.SetAttribute("Local", AddressValue(InetSocketAddress(Ipv4Address::GetAny(), VOICE_PORT)));
  ApplicationContainer voiceSink = udpSink.Install(cloud);
  voiceSink.Start(Seconds(0.0));
  voiceSink.Stop(Seconds(simTime));

  // Video (AF41) sink - Port 5001
  udpSink.SetAttribute("Local", AddressValue(InetSocketAddress(Ipv4Address::GetAny(), VIDEO_PORT)));
  ApplicationContainer videoSink = udpSink.Install(cloud);
  videoSink.Start(Seconds(0.0));
  videoSink.Stop(Seconds(simTime));

  // Background UDP (AF11) sink - Port 5002
  udpSink.SetAttribute("Local", AddressValue(InetSocketAddress(Ipv4Address::GetAny(), BG_PORT)));
  ApplicationContainer bgSink = udpSink.Install(cloud);
  bgSink.Start(Seconds(0.0));
  bgSink.Stop(Seconds(simTime));

  // Bulk TCP (BE) sink - Port 5003
  tcpSink.SetAttribute("Local", AddressValue(InetSocketAddress(Ipv4Address::GetAny(), BULK_PORT)));
  ApplicationContainer bulkSink = tcpSink.Install(cloud);
  bulkSink.Start(Seconds(0.0));
  bulkSink.Stop(Seconds(simTime));

  // Connect sink Rx callbacks for real per-packet delay measurement via TxTimeTag.
  // Each received UDP packet carries the sender's timestamp; the callback computes
  // actual end-to-end delay and stores it for proper percentile computation.
  voiceSink.Get(0)->TraceConnectWithoutContext("Rx",
      MakeBoundCallback(&CloudSinkRxCallback, uint16_t(VOICE_PORT)));
  videoSink.Get(0)->TraceConnectWithoutContext("Rx",
      MakeBoundCallback(&CloudSinkRxCallback, uint16_t(VIDEO_PORT)));
  bgSink.Get(0)->TraceConnectWithoutContext("Rx",
      MakeBoundCallback(&CloudSinkRxCallback, uint16_t(BG_PORT)));
  // Note: TCP bulk (BE) does not use TxTimeTag — BulkSendApplication doesn't tag packets.
  // BE percentiles will use FlowMonitor mean delay as a single-point estimate.

  Address voiceAddr(InetSocketAddress(cloudIp, VOICE_PORT));  // Port 5000
  Address videoAddr(InetSocketAddress(cloudIp, VIDEO_PORT));  // Port 5001
  Address bgAddr(InetSocketAddress(cloudIp, BG_PORT));        // Port 5002
  Address bulkAddr(InetSocketAddress(cloudIp, BULK_PORT));    // Port 5003

  // ===== Traffic generators on edges =====
  const double APP_START = 1.0;
  const double BULK_START = 2.0;
  Ptr<UniformRandomVariable> startJitterRv = CreateObject<UniformRandomVariable>();
  startJitterRv->SetAttribute("Min", DoubleValue(0.0));
  startJitterRv->SetAttribute("Max", DoubleValue(appStartJitter));

  ApplicationContainer voiceApps;
  ApplicationContainer bgApps;
  ApplicationContainer bulkApps;

  for (uint32_t i = 0; i < NUM_EDGES; ++i)
  {
    // Voice EF: 64 kbps, 160B
    {
      Ptr<UdpCbrApp> udpApp = CreateObject<UdpCbrApp>();
      const uint8_t tos = static_cast<uint8_t>(DSCP_EF << 2);
      udpApp->Setup(voiceAddr, DataRate("64kbps"), 160, tos, PRIO_EF);
      edges.Get(i)->AddApplication(udpApp);
      udpApp->SetStartTime(Seconds(APP_START + startJitterRv->GetValue()));
      udpApp->SetStopTime(Seconds(simTime));
      voiceApps.Add(udpApp);
    }

    // Video AF41: bursty ON/OFF UDP with DSCP 34 on port 5001
    {
      OnOffHelper video("ns3::UdpSocketFactory", videoAddr);
      video.SetAttribute("DataRate", StringValue(std::to_string(videoRateKbps) + "kbps"));
      video.SetAttribute("PacketSize", UintegerValue(1200));
      video.SetAttribute("Tos", UintegerValue(static_cast<uint8_t>(DSCP_AF41 << 2)));
      video.SetAttribute("OnTime", StringValue("ns3::ExponentialRandomVariable[Mean=" + std::to_string(videoOnMean) + "]"));
      video.SetAttribute("OffTime", StringValue("ns3::ExponentialRandomVariable[Mean=" + std::to_string(videoOffMean) + "]"));
      ApplicationContainer a = video.Install(edges.Get(i));
      double start = APP_START + startJitterRv->GetValue();
      a.Start(Seconds(start));
      a.Stop(Seconds(simTime));
      bgApps.Add(a);
    }

    // Background UDP AF11: moderate rate UDP with DSCP 10 on port 5002
    {
      const uint8_t DSCP_AF11 = 10;
      OnOffHelper bgUdp("ns3::UdpSocketFactory", bgAddr);
      bgUdp.SetAttribute("DataRate", StringValue("500kbps"));
      bgUdp.SetAttribute("PacketSize", UintegerValue(512));
      bgUdp.SetAttribute("Tos", UintegerValue(static_cast<uint8_t>(DSCP_AF11 << 2)));
      bgUdp.SetAttribute("OnTime", StringValue("ns3::ConstantRandomVariable[Constant=1.0]"));
      bgUdp.SetAttribute("OffTime", StringValue("ns3::ConstantRandomVariable[Constant=0.5]"));
      ApplicationContainer a = bgUdp.Install(edges.Get(i));
      double start = APP_START + startJitterRv->GetValue();
      a.Start(Seconds(start));
      a.Stop(Seconds(simTime));
    }

    // Bulk TCP: unlimited on port 5003
    {
      BulkSendHelper bulk("ns3::TcpSocketFactory", bulkAddr);
      bulk.SetAttribute("MaxBytes", UintegerValue(0));
      ApplicationContainer a = bulk.Install(edges.Get(i));
      a.Start(Seconds(BULK_START + startJitterRv->GetValue()));
      a.Stop(Seconds(simTime));
      bulkApps.Add(a);
    }
  }

  // ===== Scenario toggles =====
  const bool enableIntServLite = (scenario == Scenario::IntServLite || scenario == Scenario::Hybrid || scenario == Scenario::PIOnly);
  const bool enableFog  = true;  // All scenarios install fog queue discs for consistent tracing

  // If IntServLite or Hybrid, distribute EF reservation per fog and set voice app rates accordingly
  if (enableIntServLite)
  {
    std::vector<uint32_t> voicesPerFog(NUM_FOGS, 0);
    for (uint32_t i = 0; i < NUM_EDGES; ++i)
    {
      voicesPerFog[i % NUM_FOGS]++;
    }
    for (uint32_t f = 0; f < NUM_FOGS; ++f)
    {
      uint32_t count = voicesPerFog[f];
      if (count == 0) continue;
      // uint32_t perFlowKbps = std::max<uint32_t>(1u, efReserveKbps / count);
      for (uint32_t i = 0; i < NUM_EDGES; ++i)
      {
        if ((i % NUM_FOGS) == f)
        {
          // Ptr<UdpCbrApp> a = DynamicCast<UdpCbrApp>(voiceApps.Get(i));
          // if (a)
          // {
          //   a->SetRate(DataRate(std::to_string(perFlowKbps) + "kbps"));
          //   NS_LOG_INFO("Set voice app on edge " << i << " to " << perFlowKbps << " kbps (per-flow reservation)");
          // }
        }
      }
    }
  }

  // ===== TBF burst bytes =====
  DataRate tbfDR(tbfRate);
  const uint32_t burstBytes = static_cast<uint32_t>((tbfDR.GetBitRate() / 8.0) * tbfBurstTimeSec);

  // Configure QosQueueDiscFactory parameters
  QueueDiscConfig qdConfig;
  qdConfig.scenario = scenario;

  // ===== Traffic-aware minimum reservation floors =====
  // Ensure token bucket rates are NEVER below actual traffic generation rates.
  // Without this, DiffServ starves high-priority traffic (Bug: EF got 12 kbps, voice sends 64 kbps).
  const uint32_t VOICE_CBR_KBPS = 64;           // Voice CBR rate per edge
  const uint32_t VIDEO_PEAK_KBPS = videoRateKbps; // Video ON-rate per edge
  const uint32_t BG_RATE_KBPS = 500;             // BG UDP rate per edge (ON/OFF)

  // Minimum aggregate reservations based on actual traffic (with 20% headroom)
  uint32_t minEfTotal  = VOICE_CBR_KBPS * NUM_EDGES * 120 / 100;    // e.g., 64*8*1.2 = 614
  uint32_t minAf41Total = VIDEO_PEAK_KBPS * NUM_EDGES * 60 / 100;   // e.g., 500*8*0.6 = 2400 (accounting for ON/OFF)
  uint32_t minAf11Total = BG_RATE_KBPS * NUM_EDGES * 50 / 100;      // e.g., 500*8*0.5 = 2000 (accounting for ON/OFF)

  if (scenario != Scenario::Baseline) {
    // Enforce floors: CLI values can only increase, never decrease below traffic needs
    qdConfig.efKbps   = std::max(efReserveKbps, minEfTotal);
    qdConfig.af41Kbps = std::max(afReserveKbps, minAf41Total);
    qdConfig.af11Kbps = std::max(bgRateKbps / 4, minAf11Total);
    qdConfig.beKbps   = bgRateKbps * 3 / 4;
    std::cerr << "[MAIN] Traffic-aware DiffServ floors: EF=" << qdConfig.efKbps
              << " AF41=" << qdConfig.af41Kbps << " AF11=" << qdConfig.af11Kbps
              << " BE=" << qdConfig.beKbps << " kbps (minEf=" << minEfTotal
              << " minAf41=" << minAf41Total << " minAf11=" << minAf11Total << ")\n" << std::flush;
  } else {
    // Baseline: values don't matter much (full rate given to all bands)
    qdConfig.efKbps   = efReserveKbps;
    qdConfig.af41Kbps = afReserveKbps;
    qdConfig.af11Kbps = bgRateKbps / 4;
    qdConfig.beKbps   = bgRateKbps * 3 / 4;
  }
  qdConfig.tbfRate = tbfRate;
  qdConfig.burstBytes = burstBytes;
  qdConfig.mtuBytes = mtuBytes;
  qdConfig.numEdges = NUM_EDGES;
  qdConfig.numFogs = NUM_FOGS;
  qdConfig.enableAdaptiveMQ = enableAdaptiveMQ;
  qdConfig.mqTotalBytes = mqTotalBytes;
  qdConfig.mqMinEfShare = mqMinEfShare;
  qdConfig.mqRebalanceInterval = mqRebalanceInterval;
  qdConfig.enableTracing = enableTracing;
  qdConfig.edgeMaxSize = edgeQMax;
  qdConfig.fogMaxSize = fogQMax;


  // IMPORTANT: Install QueueDiscs only AFTER IP addressing is configured
  // Uses Factory Pattern for clean scenario-based installation
  for (uint32_t i = 0; i < NUM_EDGES; ++i)
  {
    Ptr<NetDevice> edgeSideDev = edgeFogDevs[i].Get(0);
    QosQueueDiscFactory::InstallEdgeQueueDisc(edgeSideDev, qdConfig);
  }

  if (enableFog)
  {
    for (uint32_t f = 0; f < NUM_FOGS; ++f)
    {
      Ptr<NetDevice> fogSideDev = fogCloudDevs[f].Get(0); // bottleneck direction
      QosQueueDiscFactory::InstallFogQueueDisc(fogSideDev, qdConfig);
    }
  }

  // Ensure output directory exists for pcap/logs
  // Must succeed or all subsequent file operations will fail
  if (outDir != "." && mkdir(outDir.c_str(), 0777) != 0 && errno != EEXIST)
  {
    std::cerr << "FATAL: Cannot create output directory '" << outDir << "': " << strerror(errno) << "\n";
    return 1;
  }

  // Setup Adaptive Rate Controller logging (after directory is created)
  if (g_adaptiveRateLoggingEnabled || scenario == Scenario::Hybrid || scenario == Scenario::PIOnly)
  {
    std::string arcLogPath = outDir + "/adaptive_rate_log_" + scenarioStr + "_seed" + std::to_string(seed) + ".csv";
    g_adaptiveRateLog.open(arcLogPath);
    if (g_adaptiveRateLog.is_open())
    {
      g_adaptiveRateLog << "time_s,measured_delay_ms,target_delay_ms,hysteresis_threshold_ms,action,prev_rate_kbps,new_rate_kbps,num_flows\n";
      std::cerr << "[MAIN] Adaptive Rate Controller logging enabled: " << arcLogPath << "\n" << std::flush;
      // Force enable logging for Hybrid/PIOnly scenario
      if (scenario == Scenario::Hybrid || scenario == Scenario::PIOnly) {
        g_adaptiveRateLoggingEnabled = true;
      }
    }
    else
    {
      std::cerr << "[MAIN] ERROR: Failed to open adaptive rate log file: " << arcLogPath << "\n" << std::flush;
    }
  }

  // ===== PCAP =====
  if (enablePcap)
  {
    std::ostringstream pcapEdgePrefix, pcapFogPrefix;
    pcapEdgePrefix << outDir << "/pcap-edgeFog-" << scenarioStr
                   << "-seed" << seed << "-run" << run << "-tbf" << tbfRate;
    pcapFogPrefix << outDir << "/pcap-fogCloud-" << scenarioStr
                  << "-seed" << seed << "-run" << run << "-tbf" << tbfRate;

    for (uint32_t i = 0; i < NUM_EDGES; ++i)
    {
      edgeFog.EnablePcap(pcapEdgePrefix.str(), edgeFogDevs[i].Get(0), true);
    }
    for (uint32_t f = 0; f < NUM_FOGS; ++f)
    {
      fogCloud.EnablePcap(pcapFogPrefix.str(), fogCloudDevs[f].Get(0), true);
    }
  }

  // ===== FlowMonitor =====
  FlowMonitorHelper flowmon;
  Ptr<FlowMonitor> monitor = flowmon.InstallAll();

  std::cout << "DEBUG: About to start time-series logging setup" << std::endl;

  // ===== Time-series logging =====
  std::cerr << "DEBUG: outDir = '" << outDir << "'" << std::endl;
  std::string tsPath = outDir + "/timeseries.csv";
  std::cerr << "DEBUG: tsPath = '" << tsPath << "'" << std::endl;
  g_timeSeries.open(tsPath, std::ios::out | std::ios::trunc);
  if (g_timeSeries.is_open())
  {
    // Dynamic header based on number of queue discs
    g_timeSeries << "scenario,seed,run,time_s";
    for (size_t i = 0; i < g_classfulQDs.size(); ++i)
    {
      g_timeSeries << ",qd" << i << ",band" << i << ",backlog" << i << ",drops" << i;
    }
    g_timeSeries << "\n";
    g_tsInterval = 1.0;
    std::cerr << "DEBUG: Scheduling LogTimeSeries with interval " << g_tsInterval << ", g_classfulQDs.size() = " << g_classfulQDs.size() << std::endl;
    Simulator::Schedule(Seconds(g_tsInterval), &LogTimeSeries);
    // Test call
    std::cerr << "DEBUG: Testing LogTimeSeries call directly" << std::endl;
    LogTimeSeries();
  }
  else
  {
    std::cerr << "DEBUG: Failed to open timeseries file: " << tsPath << std::endl;
  }

  // ===== Per-packet event logging for detailed time-series analysis =====
  if (g_enableTracing)
  {
    std::string packetEventsPath = outDir + "/packet_events.csv";
    g_packetEvents.open(packetEventsPath, std::ios::out | std::ios::trunc);
    if (g_packetEvents.is_open())
    {
      g_packetEvents << "scenario,seed,run,time_s,seq,event,dscp,class,size_bytes,packet_uid,sojourn_ms\n";
      std::cout << "Packet events logging enabled: " << packetEventsPath << "\n";
    }
    else
    {
      std::cerr << "ERROR: Failed to open packet events file: " << packetEventsPath << std::endl;
    }
  }

   // Per-hop delay logging (edge->fog)
  std::string hopPath = outDir + "/hop_delay.csv";
  g_hopDelay.open(hopPath, std::ios::out | std::ios::trunc);
  if (g_hopDelay.is_open())
  {
    g_hopDelay << "time_s,hop,delay_s\n";
  }
  Ptr<Ipv4FlowClassifier> flowClassifier = DynamicCast<Ipv4FlowClassifier>(flowmon.GetClassifier());

  // Initialize RSVP-like IntServLite controller for IntServLite/Hybrid/PIOnly scenarios
  if ((scenario == Scenario::IntServLite) || (scenario == Scenario::Hybrid) || (scenario == Scenario::PIOnly))
  {
    // RSVP capacity = per-fog bottleneck (fog→cloud 2 Mbps shared by edges on that fog)
    // This is the TRUE schedulable bandwidth, not the edge TBF rate.
    const uint32_t fogCloudLinkKbps = 2000;  // fog→cloud = 2 Mbps (hardcoded in topology)
    uint32_t edgesPerFog = std::max<uint32_t>(1u, NUM_EDGES / NUM_FOGS);
    uint32_t rsvpCapacityKbps = fogCloudLinkKbps / edgesPerFog;
    std::cerr << "[RSVP] Bottleneck capacity: fogCloudLink=" << fogCloudLinkKbps
              << " kbps, edgesPerFog=" << edgesPerFog
              << " → per-edge RSVP capacity=" << rsvpCapacityKbps << " kbps\n" << std::flush;
    RSVPLikeController::Init(monitor, flowClassifier, rsvpCapacityKbps);
    
    // ===== RSVP-LIKE FLOW REGISTRATION (PATH/RESV) =====
    NS_LOG_INFO("===== RSVP-Like Flow Registration Phase =====");
    
    // Register Voice (EF) flows - highest priority, strict bandwidth guarantee
    for (uint32_t i = 0; i < voiceApps.GetN(); ++i)
    {
      Ptr<Application> app = voiceApps.Get(i);
      {
        uint32_t requestedKbps = 64;
        
        // Submit RSVP PATH request with callback for rate enforcement
        Ptr<Application> capturedApp = app;
        RSVPLikeController::RequestReservation(app, VOICE_PORT, requestedKbps,
          std::bind(&VoiceAdmissionCallback, capturedApp, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
      }
    }
    
    // Register Video (AF41) flows - high priority, elastic bandwidth
    for (uint32_t i = 0; i < bgApps.GetN(); ++i)
    {
      Ptr<Application> app = bgApps.Get(i);
      Ptr<OnOffApplication> onoffApp = app->GetObject<OnOffApplication>();
      if (onoffApp)
      {
        Ptr<Application> capturedApp = app;
        RSVPLikeController::RequestReservation(app, VIDEO_PORT, videoRateKbps,
          [capturedApp](uint32_t flowId, AdmissionResult result, uint32_t allocated) {
            Ptr<OnOffApplication> onoff = capturedApp->GetObject<OnOffApplication>();
            if (result == AdmissionResult::ADMITTED) {
              NS_LOG_INFO("[RSVP] Video flow " << flowId << " ADMITTED: " << allocated << " kbps");
              if (onoff) onoff->SetAttribute("DataRate", StringValue(std::to_string(allocated) + "kbps"));
            } else if (result == AdmissionResult::ADMITTED_REDUCED) {
              NS_LOG_WARN("[RSVP] Video flow " << flowId << " ADMITTED_REDUCED: " << allocated << " kbps");
              if (onoff) onoff->SetAttribute("DataRate", StringValue(std::to_string(allocated) + "kbps"));
            } else {
              NS_LOG_ERROR("[RSVP] Video flow " << flowId << " REJECTED - throttling to 1 kbps");
              if (onoff) onoff->SetAttribute("DataRate", StringValue(std::to_string(1) + "kbps"));
            }
          });
      }
    }
    
    // Register Bulk TCP (BE) flows - lowest priority, best effort
    for (uint32_t i = 0; i < bulkApps.GetN(); ++i)
    {
      Ptr<Application> app = bulkApps.Get(i);
      RSVPLikeController::RequestReservation(app, BULK_PORT, 50,
        [](uint32_t flowId, AdmissionResult result, uint32_t allocated) {
          if (result == AdmissionResult::ADMITTED)
            NS_LOG_INFO("[RSVP] Bulk flow " << flowId << " ADMITTED: " << allocated << " kbps");
          else
            NS_LOG_INFO("[RSVP] Bulk flow " << flowId << " best-effort mode");
        });
    }
    
    NS_LOG_INFO("===== Flow Registration Complete =====");

    // ===== IntServLite Queue-Disc Reconfiguration =====
    // KEY DIFFERENTIATOR vs DiffServ: After RSVP admission, reconfigure queue disc
    // token rates to GUARANTEE admitted reservations. Admitted EF/AF41 get their
    // reserved bandwidth as token rates; remaining capacity goes to AF11/BE.
    if (scenario == Scenario::IntServLite)
    {
      uint32_t admittedEfKbps  = RSVPLikeController::GetClassReserved(VOICE_PORT);
      uint32_t admittedAf41Kbps = RSVPLikeController::GetClassReserved(VIDEO_PORT);

      // Total TBF rate sets the upper bound for token allocation
      DataRate tbfDR2(tbfRate);
      uint32_t tbfKbps = tbfDR2.GetBitRate() / 1000;

      // ===== Compute AGGREGATE token rates with EF traffic-rate floor =====
      // CRITICAL: Per-edge EF token rate must be >= voice CBR rate (64 kbps),
      // otherwise the token bucket starves and the NS-3 event scheduler stalls.
      // Only EF (voice) requires a hard floor because it is constant-bit-rate.
      // AF41/AF11 are ON/OFF (drain during OFF), BE is TCP (congestion-controlled).
      const uint32_t VOICE_RATE_KBPS = 64;  // CBR voice rate per edge

      // Aggregate EF: max(admitted*1.2, voiceRate*numEdges*1.2) — ensure per-edge ≥ 77 kbps
      uint32_t efTotal = std::max<uint32_t>(
          admittedEfKbps * 120 / 100,
          VOICE_RATE_KBPS * NUM_EDGES * 120 / 100);
      // Aggregate AF41: admitted * 1.2 (no traffic-rate floor needed for ON/OFF traffic)
      uint32_t af41Total = std::max<uint32_t>(1u, admittedAf41Kbps * 120 / 100);
      // Remaining capacity for AF11/BE
      uint32_t reserved = efTotal + af41Total;
      uint32_t remaining = (reserved < tbfKbps) ? (tbfKbps - reserved) : 2;
      uint32_t af11Total = std::max<uint32_t>(1u, remaining * 40 / 100);
      uint32_t beTotal   = std::max<uint32_t>(1u, remaining * 60 / 100);

      // ===== Divide aggregates into per-edge token rates =====
      uint32_t efPerEdge   = std::max<uint32_t>(1u, efTotal / NUM_EDGES);
      uint32_t af41PerEdge = std::max<uint32_t>(1u, af41Total / NUM_EDGES);
      uint32_t af11PerEdge = std::max<uint32_t>(1u, af11Total / NUM_EDGES);
      uint32_t bePerEdge   = std::max<uint32_t>(1u, beTotal / NUM_EDGES);

      // ===== Compute per-fog token rates =====
      // Each fog aggregates traffic from (NUM_EDGES / NUM_FOGS) edges
      uint32_t edgesPerFog = std::max<uint32_t>(1u, NUM_EDGES / NUM_FOGS);
      uint32_t efPerFog   = efPerEdge * edgesPerFog;
      uint32_t af41PerFog = af41PerEdge * edgesPerFog;
      uint32_t af11PerFog = af11PerEdge * edgesPerFog;
      uint32_t bePerFog   = bePerEdge * edgesPerFog;

      std::cerr << "[IntServLite] Post-RSVP queue disc reconfiguration:\n"
                << "  Admitted: EF=" << admittedEfKbps << " AF41=" << admittedAf41Kbps << " kbps\n"
                << "  Aggregate totals: EF=" << efTotal << " AF41=" << af41Total
                << " AF11=" << af11Total << " BE=" << beTotal
                << " (sum=" << (efTotal+af41Total+af11Total+beTotal) << ", tbf=" << tbfKbps << ")\n"
                << "  Per-edge rates: EF=" << efPerEdge << " AF41=" << af41PerEdge
                << " AF11=" << af11PerEdge << " BE=" << bePerEdge << " kbps\n"
                << "  Per-fog rates:  EF=" << efPerFog << " AF41=" << af41PerFog
                << " AF11=" << af11PerFog << " BE=" << bePerFog << " kbps"
                << " (edgesPerFog=" << edgesPerFog << ")\n" << std::flush;

      // Apply per-edge RSVP-derived rates to edge queue discs (first NUM_EDGES in g_classfulQDs)
      for (uint32_t i = 0; i < NUM_EDGES && i < g_classfulQDs.size(); ++i) {
        g_classfulQDs[i]->SetAttribute("EfRate", DataRateValue(DataRate(std::to_string(efPerEdge) + "kbps")));
        g_classfulQDs[i]->SetAttribute("AfRate", DataRateValue(DataRate(std::to_string(af41PerEdge) + "kbps")));
        g_classfulQDs[i]->SetAttribute("Af11Rate", DataRateValue(DataRate(std::to_string(af11PerEdge) + "kbps")));
        g_classfulQDs[i]->SetAttribute("BgRate", DataRateValue(DataRate(std::to_string(bePerEdge) + "kbps")));
      }

      // Apply per-fog RSVP-derived rates to fog queue discs (after edge QDs in g_classfulQDs)
      for (uint32_t f = 0; f < NUM_FOGS && (NUM_EDGES + f) < g_classfulQDs.size(); ++f) {
        g_classfulQDs[NUM_EDGES + f]->SetAttribute("EfRate", DataRateValue(DataRate(std::to_string(efPerFog) + "kbps")));
        g_classfulQDs[NUM_EDGES + f]->SetAttribute("AfRate", DataRateValue(DataRate(std::to_string(af41PerFog) + "kbps")));
        g_classfulQDs[NUM_EDGES + f]->SetAttribute("Af11Rate", DataRateValue(DataRate(std::to_string(af11PerFog) + "kbps")));
        g_classfulQDs[NUM_EDGES + f]->SetAttribute("BgRate", DataRateValue(DataRate(std::to_string(bePerFog) + "kbps")));
      }
    }
  }

  // Start adaptive reservation controller for Hybrid / PIOnly scenarios
  if (scenario == Scenario::Hybrid || scenario == Scenario::PIOnly)
  {
    // Convert TBF rate to kbps for controller
    DataRate tbfDataRate(tbfRate);
    uint32_t totalBottleneckKbps = tbfDataRate.GetBitRate() / 1000;

    bool useMl = (scenario == Scenario::Hybrid);  // ML layers only for Hybrid
    std::cerr << "[DEBUG] Initializing Adaptive Controller (" << (useMl ? "ML-augmented" : "PI-only") << ") with bottleneck=" << totalBottleneckKbps << "kbps" << std::endl;
    AdaptiveReservationController::Init(monitor, flowClassifier, voiceApps, bgApps,
                                        efReserveKbps, adaptiveStepKbps, adaptiveSampleInterval,
                                        adaptiveMaxEfKbps, adaptiveEfDelayTargetMs, totalBottleneckKbps,
                                        useMl);
    NS_LOG_INFO("Adaptive Reservation Controller initialized (" << (useMl ? "ML" : "PI") << ") with target " << adaptiveEfDelayTargetMs << "ms");
    std::cerr << "[MAIN] Adaptive Controller initialized (" << (useMl ? "ML" : "PI") << "): EF target=" << adaptiveEfDelayTargetMs << "ms, initial rate=" << efReserveKbps << "kbps, bottleneck=" << totalBottleneckKbps << "kbps" << std::endl;
  }

  // If tracing enabled, connect global trace hooks to capture queue and queue-disc events
  if (g_enableTracing)
  {
    std::cout << "Tracing enabled via CLI flag" << "\n" << std::flush;
    // Note: Direct trace connections are already set up in:
    // - CheckConfig() for internal DropTailQueues
    // - InstallFogClassfulTbf() and InstallEdgeClassfulTbf() for root QueueDiscs
    // Global wildcard Config::Connect calls are commented out as they fail to match paths
    // Config::Connect("/**/Drop", MakeCallback(&QdDropTracerCtx));
    // Config::Connect("/**/DropBeforeEnqueue", MakeCallback(&QdDropTracerQDContext));
    // Config::Connect("/**/DropAfterDequeue", MakeCallback(&QdDropTracerQDContext));
    // Config::Connect("/**/Enqueue", MakeCallback(&QdEnqueueTracer));
    // Config::Connect("/**/Dequeue", MakeCallback(&QdDequeueTracer));
  }

  Simulator::Stop(Seconds(simTime));
  Simulator::Run();

  // ===== Print RSVP-Like Controller Statistics =====
  if ((scenario == Scenario::IntServLite) || (scenario == Scenario::Hybrid) || (scenario == Scenario::PIOnly))
  {
    std::cout << "\n";
    RSVPLikeController::PrintStatistics();
    
    // Export RSVP flow statistics to CSV
    std::string rsvpCsvPath = outDir + "/rsvp_flows.csv";
    std::ofstream rsvpCsv(rsvpCsvPath);
    if (rsvpCsv.is_open())
    {
      rsvpCsv << "flowId,dstPort,requestedKbps,allocatedKbps,priority,admitted,active,pathMsgs,resvMsgs,refreshMsgs\n";
      for (const auto& kv : RSVPLikeController::GetFlows())
      {
        const FlowReservation& f = kv.second;
        rsvpCsv << f.flowId << "," << f.dstPort << "," << f.requestedBwKbps << "," 
                << f.allocatedBwKbps << "," << (int)f.priority << ","
                << (f.admitted ? "1" : "0") << "," << (f.active ? "1" : "0") << ","
                << f.pathMsgsSent << "," << f.resvMsgsReceived << "," << f.refreshMsgsSent << "\n";
      }
      rsvpCsv.close();
      std::cout << "RSVP flow statistics exported to: " << rsvpCsvPath << "\n";
    }
  }

  // FlowMonitor XML
  std::ostringstream xmlName;
  xmlName << outDir << "/flowmon-" << scenarioStr
          << "-seed" << seed << "-run" << run << "-tbf" << tbfRate << ".xml";
  NS_LOG_INFO("Writing FlowMonitor to " << xmlName.str());
  NS_LOG_INFO("Installed classful QDs: " << g_classfulQDs.size());
  monitor->SerializeToXmlFile(xmlName.str(), true, true);

  // Dump installed Classful MQ stats (4 bands: EF, AF41, AF11, BE)
  auto DumpMqStats = [&](const std::string &outDirPath) {
    std::ostringstream fname;
    fname << outDirPath << "/mq_stats.csv";
    std::ofstream fout(fname.str());
    fout << "idx,efDropped,af41Dropped,af11Dropped,beDropped,efAlloc,af41Alloc,af11Alloc,beAlloc,enableAdaptiveMQ\n";
    for (size_t i = 0; i < g_classfulQDs.size(); ++i)
    {
      Ptr<ClassfulTbfQueueDisc> c = g_classfulQDs[i];
      if (c)
      {
        uint64_t efD, af41D, af11D, beD; uint32_t efA, af41A, af11A, beA; bool enabled;
        c->GetMqStats(efD, af41D, af11D, beD, efA, af41A, af11A, beA, enabled);
        fout << i << "," << efD << "," << af41D << "," << af11D << "," << beD 
             << "," << efA << "," << af41A << "," << af11A << "," << beA 
             << "," << (enabled ? "1" : "0") << "\n";
      }
    }
    fout.close();
  };

  DumpMqStats(outDir);

  // Aggregate stats by destination port (with per-packet delay/jitter collection)
  std::map<uint16_t, ClassAgg> aggByPort;
  std::map<FlowId, std::vector<double>> perFlowDelays;  // For per-flow fairness
  std::map<FlowId, double> perFlowThroughput;
  
  auto classifier = DynamicCast<Ipv4FlowClassifier>(flowmon.GetClassifier());
  NS_ABORT_MSG_IF(!classifier, "FlowMonitor classifier is null");

  const auto stats = monitor->GetFlowStats();
  for (const auto& kv : stats)
  {
    const FlowId fid = kv.first;
    const FlowMonitor::FlowStats& st = kv.second;

    Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(fid);
    const uint16_t dstPort = t.destinationPort;

    if (dstPort != VOICE_PORT && dstPort != VIDEO_PORT && dstPort != BG_PORT && dstPort != BULK_PORT)
    {
      continue;
    }

    ClassAgg& a = aggByPort[dstPort];
    a.txPackets += st.txPackets;
    a.rxPackets += st.rxPackets;
    a.lostPackets += st.lostPackets;
    a.txBytes += st.txBytes;
    a.rxBytes += st.rxBytes;

    a.sumDelaySec += st.delaySum.GetSeconds();
    a.sumJitterSec += st.jitterSum.GetSeconds();

    a.rxDelaySamples += st.rxPackets;
    if (st.rxPackets > 1)
    {
      a.rxJitterSamples += (st.rxPackets - 1);
    }
    
    // Per-packet delays are collected via CloudSinkRxCallback (TxTimeTag-based).
    // They will be assigned to aggByPort[port].delaysSec after this loop.
    // For per-flow fairness tracking:
    if (st.rxPackets > 0)
    {
      double meanDelay = st.delaySum.GetSeconds() / st.rxPackets;
      perFlowDelays[fid].push_back(meanDelay);
    }
    
    // Per-flow throughput for fairness index
    double duration = st.timeLastRxPacket.GetSeconds() - st.timeFirstTxPacket.GetSeconds();
    if (duration > 0.0)
    {
      perFlowThroughput[fid] = (st.rxBytes * 8.0) / duration;  // bps
    }
  }

  // Assign real per-packet delays from TxTimeTag-based measurement to each class.
  // For UDP classes (EF, AF41, AF11): uses actual per-packet delays from CloudSinkRxCallback.
  // For TCP class (BE): falls back to FlowMonitor mean delay (TxTimeTag not available).
  for (auto& portKv : aggByPort)
  {
    uint16_t port = portKv.first;
    auto ppIt = g_perPacketDelays.find(port);
    if (ppIt != g_perPacketDelays.end() && !ppIt->second.empty())
    {
      // Real per-packet delays available — use them for accurate percentile computation
      portKv.second.delaysSec = ppIt->second;
      NS_LOG_INFO("Port " << port << ": " << ppIt->second.size()
                  << " real per-packet delay samples for percentile computation");
    }
    else if (portKv.second.rxDelaySamples > 0)
    {
      // Fallback for TCP flows (no TxTimeTag): use FlowMonitor mean delay as single estimate.
      // This makes P50==P95==P99==mean for BE, which is documented and honest.
      double meanDelay = portKv.second.sumDelaySec / portKv.second.rxDelaySamples;
      portKv.second.delaysSec.push_back(meanDelay);
      NS_LOG_WARN("Port " << port << ": No per-packet delay data (TCP?), using FlowMonitor mean");
    }
  }

  // Compute fairness metrics (Objective 6)
  std::map<uint16_t, double> jainIndexByClass;
  for (const auto& portKv : aggByPort)
  {
    uint16_t port = portKv.first;
    std::vector<double> classThroughputs;
    
    // Collect per-flow throughputs for this class
    for (const auto& flowKv : perFlowThroughput)
    {
      FlowId fid = flowKv.first;
      Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(fid);
      if (t.destinationPort == port)
      {
        classThroughputs.push_back(flowKv.second);
      }
    }
    
    jainIndexByClass[port] = ComputeJainsFairnessIndex(classThroughputs);
  }

  AppendCsv(outDir + "/" + csvName, scenarioStr, seed, run, tbfRate, simTime, aggByPort, jainIndexByClass);

  // IMPORTANT: Destroy simulator FIRST, then close files
  // This ensures all scheduled events complete and no callbacks try to write after close
  Simulator::Destroy();

  // Clear packet timestamp map to release memory (entries may remain if packets never dequeued)
  g_enqueueTimestamps.clear();

  // Close time-series log files AFTER Simulator::Destroy()
  if (g_timeSeries.is_open())
  {
    g_timeSeries.close();
  }
  if (g_hopDelay.is_open())
  {
    g_hopDelay.close();
  }
  if (g_packetEvents.is_open())
  {
    std::cout << "Packet events logged: " << g_eventSeq << " events\n";
    g_packetEvents.close();
  }
  if (g_adaptiveRateLog.is_open())
  {
    g_adaptiveRateLog.close();
    std::cout << "Adaptive Rate Controller log closed\n";
  }

  return 0;
}
