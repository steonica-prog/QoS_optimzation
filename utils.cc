#include "utils.h"
#include "simulation-config.h"
#include "tx-time-tag.h"
#include "queue-disc-helpers.h"
#include "classful-tbf-queue-disc.h"
#include <ns3/log.h>
#include <ns3/traffic-control-helper.h>
#include <ns3/queue-size.h>
#include <ns3/ipv4-header.h>
#include <ns3/ipv4-queue-disc-item.h>
#include <algorithm>

// NS_LOG_COMPONENT_DEFINE("Utils");  // Removed duplicate

// Global variables (declared in simulation-config.h)
// std::map<uint64_t, ns3::Time> g_enqueueTimestamps;  // Moved to main file
std::vector<Ptr<ClassfulTbfQueueDisc>> g_classfulQDs;
std::ofstream g_timeSeries;
std::ofstream g_packetEvents;
std::ofstream g_hopDelay;
std::ofstream g_adaptiveRateLog;

// Global variables
double g_tsInterval = 1.0;
uint64_t g_eventSeq = 0;
uint32_t g_seed = 1;
uint32_t g_run = 1;
bool g_enableDscpPortFallback = true;
bool g_enableTracing = false;
uint32_t g_traceSampleRate = 1;
uint32_t g_traceVerbosity = 1;
std::string g_aqmMode = "none";
bool g_enableAQM = false;
TrafficPattern g_trafficPattern = TrafficPattern::CBR;
bool g_adaptiveRateLoggingEnabled = false;
std::string g_traceFilter = "all";
uint64_t g_tracePacketCounter = 0;

// Data structures

// Helper to map DSCP to traffic class name
std::string DscpToClassName(uint8_t dscp)
{
  switch (dscp)
  {
    case 46: return "EF";
    case 34: return "AF41";
    case 0:  return "BE";
    default: return "OTHER";
  }
}

// Get DSCP from QueueDiscItem
uint8_t GetDscpFromItem(Ptr<const QueueDiscItem> item)
{
  Ptr<const Ipv4QueueDiscItem> ipv4Item = DynamicCast<const Ipv4QueueDiscItem>(item);
  if (ipv4Item)
  {
    Ipv4Header hdr = ipv4Item->GetHeader();
    return (hdr.GetTos() >> 2) & 0x3F;  // DSCP is in bits 7:2 of TOS
  }
  return 0;
}

// Check if packet should be traced based on filter
bool ShouldTrace(uint8_t dscp)
{
  if (g_traceFilter == "none") {
    return false;
  }
  if (g_traceFilter == "all") {
    return true;
  }

  std::string className = DscpToClassName(dscp);

  if (g_traceFilter == "ef" && className == "EF") {
    return true;
  }
  if (g_traceFilter == "af" && (className == "AF41" || className == "AF11")) {
    return true;
  }
  if (g_traceFilter == "be" && className == "BE") {
    return true;
  }

  return false;
}

// Simple static tracers for queue-disc events (with Objective 8 filtering)
void QdEnqueueTracer(Ptr<const QueueDiscItem> item)
{
  const uint8_t dscp = GetDscpFromItem(item);
  std::cout << "DEBUG: QdEnqueueTracer called with dscp=" << static_cast<uint32_t>(dscp) << std::endl;
  
  if (!ShouldTrace(dscp)) {
    std::cout << "DEBUG: QdEnqueueTracer filtered out dscp=" << static_cast<uint32_t>(dscp) << std::endl;
    return;
  }

  std::cout << "DEBUG: QdEnqueueTracer processing dscp=" << static_cast<uint32_t>(dscp) << std::endl;

  // Store enqueue timestamp for sojourn calculation
  uint64_t uid = item->GetPacket()->GetUid();
  g_enqueueTimestamps[uid] = Simulator::Now();

  if (g_traceVerbosity >= 1)
  {
    std::cout << Simulator::Now().GetSeconds() << ": TRACE QD ENQ dscp=" << static_cast<uint32_t>(dscp)
              << " size=" << item->GetSize() << "\n" << std::flush;
  }

  // Write to per-packet CSV if open
  if (g_packetEvents.is_open())
  {
    g_packetEvents << std::fixed << std::setprecision(6)
                   << g_scenarioStr << "," << g_seed << "," << g_run << ","
                   << Simulator::Now().GetSeconds() << ","
                   << ++g_eventSeq << ","
                   << "ENQ,"
                   << static_cast<uint32_t>(dscp) << ","
                   << DscpToClassName(dscp) << ","
                   << item->GetSize() << ","
                   << uid << ","
                   << "0" << "\n";  // sojourn=0 for enqueue
  }
}

void QdDequeueTracer(Ptr<const QueueDiscItem> item)
{
  const uint8_t dscp = GetDscpFromItem(item);
  if (!ShouldTrace(dscp)) return;

  // Calculate sojourn time
  uint64_t uid = item->GetPacket()->GetUid();
  double sojournMs = 0.0;
  auto it = g_enqueueTimestamps.find(uid);
  if (it != g_enqueueTimestamps.end())
  {
    sojournMs = (Simulator::Now() - it->second).GetMilliSeconds();
    g_enqueueTimestamps.erase(it);
  }

  if (g_traceVerbosity >= 1)
  {
    std::cout << Simulator::Now().GetSeconds() << ": TRACE QD DEQ dscp=" << static_cast<uint32_t>(dscp)
              << " size=" << item->GetSize() << " sojourn=" << sojournMs << "ms\n" << std::flush;
  }

  // Write to per-packet CSV if open
  if (g_packetEvents.is_open())
  {
    g_packetEvents << std::fixed << std::setprecision(6)
                   << g_scenarioStr << "," << g_seed << "," << g_run << ","
                   << Simulator::Now().GetSeconds() << ","
                   << ++g_eventSeq << ","
                   << "DEQ,"
                   << static_cast<uint32_t>(dscp) << ","
                   << DscpToClassName(dscp) << ","
                   << item->GetSize() << ","
                   << uid << ","
                   << std::setprecision(3) << sojournMs << "\n";
  }
}

void QdDropTracer(Ptr<const QueueDiscItem> item)
{
  const uint8_t dscp = GetDscpFromItem(item);
  if (!ShouldTrace(dscp)) return;

  // Remove from enqueue timestamps if present
  uint64_t uid = item->GetPacket()->GetUid();
  g_enqueueTimestamps.erase(uid);

  if (g_traceVerbosity >= 1)
  {
    std::cout << Simulator::Now().GetSeconds() << ": TRACE QD DROP dscp=" << static_cast<uint32_t>(dscp)
              << " size=" << item->GetSize() << "\n" << std::flush;
  }

  // Write to per-packet CSV if open
  if (g_packetEvents.is_open())
  {
    g_packetEvents << std::fixed << std::setprecision(6)
                   << g_scenarioStr << "," << g_seed << "," << g_run << ","
                   << Simulator::Now().GetSeconds() << ","
                   << ++g_eventSeq << ","
                   << "DROP,"
                   << static_cast<uint32_t>(dscp) << ","
                   << DscpToClassName(dscp) << ","
                   << item->GetSize() << ","
                   << uid << ","
                   << "0" << "\n";  // no sojourn for dropped packets
  }
}

// Context-aware (includes source object path) generic queue Drop tracer
void QdDropTracerQD(Ptr<const QueueDiscItem> item, const char* reason)
{
  if (!g_enableTracing) return;
  const uint8_t dscp = GetDscpFromItem(item);
  if (!ShouldTrace(dscp)) return;
  if (g_traceVerbosity >= 1)
  {
    std::cout << Simulator::Now().GetSeconds() << ": TRACE QD DROP_QD dscp=" << static_cast<uint32_t>(dscp)
              << " size=" << item->GetSize() << " reason=" << (reason ? reason : "") << "\n" << std::flush;
  }
}

// ================= FAIRNESS AND QUALITY METRICS =================

// Compute Jain's Fairness Index: JFI = (sum x_i)^2 / (n * sum x_i^2)
// Returns value in [0, 1]; 1 = perfect fairness, 1/n = worst
double ComputeJainsFairnessIndex(const std::vector<double>& values)
{
  if (values.empty()) return 1.0;  // Trivially fair

  double sum = 0.0;
  double sumSquares = 0.0;
  for (double x : values)
  {
    sum += x;
    sumSquares += (x * x);
  }

  if (sumSquares < 1e-9) return 1.0;  // All zeros = fair

  double n = static_cast<double>(values.size());
  return (sum * sum) / (n * sumSquares);
}

// Compute percentile from sorted vector
double ComputePercentile(const std::vector<double>& sorted, double percentile)
{
  if (sorted.empty()) return 0.0;

  double idx = (percentile / 100.0) * (sorted.size() - 1);
  size_t lower = static_cast<size_t>(std::floor(idx));
  size_t upper = static_cast<size_t>(std::ceil(idx));

  if (lower >= sorted.size()) lower = sorted.size() - 1;
  if (upper >= sorted.size()) upper = sorted.size() - 1;

  double weight = idx - std::floor(idx);
  return sorted[lower] * (1.0 - weight) + sorted[upper] * weight;
}

// ================= TIME SERIES LOGGING =================

// LogTimeSeries function moved to master-simulation.cc to avoid linking issues

// ================= EDGE-FOG RX TRACER =================

void EdgeFogRxTracer(Ptr<const Packet> packet)
{
  TxTimeTag tag;
  if (packet->PeekPacketTag(tag))
  {
    double delay = (Simulator::Now() - tag.GetTime()).GetSeconds();
    if (g_hopDelay.is_open())
    {
      g_hopDelay << std::fixed << std::setprecision(6)
                 << Simulator::Now().GetSeconds() << ",edge-fog," << delay << "\n";
    }
  }
}

// ================= QUEUE DISC FACTORY =================

// QosQueueDiscFactory - Factory for installing scenario-appropriate queue discs
void QosQueueDiscFactory::InstallEdgeQueueDisc(Ptr<NetDevice> dev, const QueueDiscConfig& cfg)
{
  switch (cfg.scenario)
  {
    case Scenario::Baseline:
      // Baseline: Use ClassfulTbf for tracing capability (but with simple configuration)
      InstallEdgeClassfulTbf(dev, cfg.efKbps, cfg.tbfRate, cfg.burstBytes, cfg.mtuBytes,
                             false, cfg.mqTotalBytes, cfg.mqMinEfShare,
                             cfg.mqRebalanceInterval, cfg.enableTracing, cfg.edgeMaxSize);
      break;

    case Scenario::DiffServ:
      // DiffServ: Use ClassfulTbf for tracing capability
      InstallEdgeClassfulTbf(dev, cfg.efKbps, cfg.tbfRate, cfg.burstBytes, cfg.mtuBytes,
                             false, cfg.mqTotalBytes, cfg.mqMinEfShare,
                             cfg.mqRebalanceInterval, cfg.enableTracing, cfg.edgeMaxSize);
      break;

    case Scenario::IntServLite:
    case Scenario::Hybrid:
    {
      // IntServLite/Hybrid: Classful TBF with per-class reservations
      uint32_t efPerEdge = std::max<uint32_t>(1u, cfg.efKbps / cfg.numEdges);
      InstallEdgeClassfulTbf(dev, efPerEdge, cfg.tbfRate, cfg.burstBytes, cfg.mtuBytes,
                             cfg.enableAdaptiveMQ, cfg.mqTotalBytes, cfg.mqMinEfShare,
                             cfg.mqRebalanceInterval, cfg.enableTracing, cfg.edgeMaxSize);
      break;
    }
  }
}

void QosQueueDiscFactory::InstallFogQueueDisc(Ptr<NetDevice> dev, const QueueDiscConfig& cfg)
{
  switch (cfg.scenario)
  {
    case Scenario::Baseline:
      // Baseline: Use ClassfulTbf for tracing capability
      InstallFogClassfulTbf(dev, cfg.efKbps, cfg.af41Kbps, cfg.af11Kbps, cfg.beKbps,
                            cfg.burstBytes, cfg.mtuBytes, false,
                            cfg.mqTotalBytes, cfg.mqMinEfShare, cfg.mqRebalanceInterval,
                            cfg.enableTracing, cfg.fogMaxSize);
      break;

    case Scenario::DiffServ:
      // DiffServ: Use ClassfulTbf for tracing capability
      InstallFogClassfulTbf(dev, cfg.efKbps, cfg.af41Kbps, cfg.af11Kbps, cfg.beKbps,
                            cfg.burstBytes, cfg.mtuBytes, false,
                            cfg.mqTotalBytes, cfg.mqMinEfShare, cfg.mqRebalanceInterval,
                            cfg.enableTracing, cfg.fogMaxSize);
      break;

    case Scenario::IntServLite:
    case Scenario::Hybrid:
    {
      // IntServLite/Hybrid: Classful TBF with 4-band reservations
      // Split reservations evenly across fogs (4 bands: EF, AF41, AF11, BE)
      uint32_t efPerFog = cfg.efKbps;  // Use total EF reservation for fog bottleneck
      uint32_t af41PerFog = cfg.af41Kbps;  // Use total AF41 reservation
      uint32_t af11PerFog = cfg.af11Kbps;
      uint32_t bePerFog = cfg.beKbps;
      InstallFogClassfulTbf(dev, efPerFog, af41PerFog, af11PerFog, bePerFog,
                            cfg.burstBytes, cfg.mtuBytes, cfg.enableAdaptiveMQ,
                            cfg.mqTotalBytes, cfg.mqMinEfShare, cfg.mqRebalanceInterval,
                            cfg.enableTracing, cfg.fogMaxSize);
      break;
    }
  }
}

void LogAdaptiveRate(double measuredDelayMs, double targetDelayMs, double hysteresisThresholdMs,
                     const std::string& action, uint32_t prevRateKbps, uint32_t newRateKbps,
                     uint32_t numFlows)
{
  if (!g_adaptiveRateLoggingEnabled || !g_adaptiveRateLog.is_open()) return;

  g_adaptiveRateLog << std::fixed << std::setprecision(6)
                    << Simulator::Now().GetSeconds() << ","
                    << std::setprecision(3) << measuredDelayMs << ","
                    << targetDelayMs << ","
                    << hysteresisThresholdMs << ","
                    << action << ","
                    << prevRateKbps << ","
                    << newRateKbps << ","
                    << numFlows << "\n";
}

void AppendCsv(const std::string& csvPath, const std::string& scenario, uint32_t seed, uint32_t run,
               const std::string& tbfRate, double simTime,
               const std::map<uint16_t, ClassAgg>& aggByPort,
               const std::map<uint16_t, double>& jainIndexByClass)
{
  std::cout << "DEBUG: AppendCsv called with path: " << csvPath << std::endl;
  std::cout << "DEBUG: aggByPort size: " << aggByPort.size() << std::endl;

  std::ofstream fout(csvPath, std::ios::app);
  if (!fout.is_open())
  {
    std::cerr << "ERROR: Cannot open CSV file for writing: " << csvPath << " (errno: " << errno << ")" << std::endl;
    return;
  }

  std::cout << "DEBUG: Successfully opened CSV file: " << csvPath << std::endl;

  // Write header if file is empty
  fout.seekp(0, std::ios::end);
  std::streampos fileSize = fout.tellp();
  std::cout << "DEBUG: File size: " << fileSize << " bytes" << std::endl;
  if (fileSize == 0)
  {
    fout << "scenario,seed,run,tbfRate,simTime,port,txPkts,rxPkts,lostPkts,txBytes,rxBytes,throughput_Mbps,meanDelay_ms,meanJitter_ms,p50Delay_ms,p90Delay_ms,p95Delay_ms,p99Delay_ms,jainIndex,run_id\n";
    std::cout << "DEBUG: Wrote CSV header" << std::endl;
  }

  std::string runId = scenario + "_seed" + std::to_string(seed);

  for (const auto& kv : aggByPort)
  {
    uint16_t port = kv.first;
    const ClassAgg& agg = kv.second;

    // Calculate throughput (Mbps)
    double throughputMbps = (agg.rxBytes * 8.0) / (simTime * 1000000.0);

    // Calculate mean delay and jitter
    double meanDelayMs = 0.0;
    double meanJitterMs = 0.0;
    if (agg.rxDelaySamples > 0)
    {
      meanDelayMs = (agg.sumDelaySec / agg.rxDelaySamples) * 1000.0;
    }
    if (agg.rxJitterSamples > 0)
    {
      meanJitterMs = (agg.sumJitterSec / agg.rxJitterSamples) * 1000.0;
    }

    // Calculate percentiles
    std::vector<double> sortedDelays = agg.delaysSec;
    std::sort(sortedDelays.begin(), sortedDelays.end());
    double p50DelayMs = ComputePercentile(sortedDelays, 50.0) * 1000.0;
    double p90DelayMs = ComputePercentile(sortedDelays, 90.0) * 1000.0;
    double p95DelayMs = ComputePercentile(sortedDelays, 95.0) * 1000.0;
    double p99DelayMs = ComputePercentile(sortedDelays, 99.0) * 1000.0;

    // Get Jain's fairness index for this class
    double jainIndex = 0.0;
    auto jainIt = jainIndexByClass.find(port);
    if (jainIt != jainIndexByClass.end())
    {
      jainIndex = jainIt->second;
    }

    fout << scenario << "," << seed << "," << run << "," << tbfRate << "," << simTime << ","
         << port << "," << agg.txPackets << "," << agg.rxPackets << "," << agg.lostPackets << ","
         << agg.txBytes << "," << agg.rxBytes << "," << std::fixed << std::setprecision(6) << throughputMbps << ","
         << std::setprecision(6) << meanDelayMs << "," << meanJitterMs << ","
         << p50DelayMs << "," << p90DelayMs << "," << p95DelayMs << "," << p99DelayMs << ","
         << std::setprecision(6) << jainIndex << "," << runId << "\n";
  }

  fout.close();
  std::cout << "DEBUG: Closed CSV file: " << csvPath << std::endl;
}