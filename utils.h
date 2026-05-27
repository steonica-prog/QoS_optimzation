#ifndef UTILS_H
#define UTILS_H

#include <string>
#include <vector>
#include <map>
#include <fstream>
#include <ns3/core-module.h>
#include <ns3/network-module.h>
#include <ns3/traffic-control-module.h>
#include "simulation-config.h"

// Forward declarations
class ClassfulTbfQueueDisc;

// Structs
struct ClassAgg {
  uint64_t packets = 0;
  uint64_t bytes = 0;
  double throughputMbps = 0.0;
  double avgDelayMs = 0.0;
  double avgJitterMs = 0.0;
  double lossRate = 0.0;
  uint64_t txPackets = 0;
  uint64_t rxPackets = 0;
  uint64_t lostPackets = 0;
  // Additional fields used in main
  uint64_t txBytes = 0;
  uint64_t rxBytes = 0;
  double sumDelaySec = 0.0;
  double sumJitterSec = 0.0;
  uint64_t rxDelaySamples = 0;
  uint64_t rxJitterSamples = 0;
  std::vector<double> delaysSec;
  std::vector<double> jittersSec;
};

struct QueueDiscConfig {
  Scenario scenario;
  uint32_t afReserveKbps;
  uint32_t efReserveKbps;
  bool enableAdaptiveMQ;
  uint32_t numEdges;
  uint32_t numFogs;
  std::string tbfRate;
  // Additional fields used in main
  uint32_t efKbps = 0;
  uint32_t af41Kbps = 0;
  uint32_t af11Kbps = 0;
  uint32_t beKbps = 0;
  uint32_t burstBytes = 0;
  uint32_t mtuBytes = 0;
  uint32_t mqTotalBytes = 0;
  double mqMinEfShare = 0.0;
  double mqRebalanceInterval = 1.0;
  bool enableTracing = false;
  std::string edgeMaxSize;
  std::string fogMaxSize;
};

// Global variables
extern double g_tsInterval;
extern uint64_t g_eventSeq;
extern uint32_t g_seed;
extern uint32_t g_run;
extern bool g_enableDscpPortFallback;
extern bool g_enableTracing;
extern uint32_t g_traceSampleRate;
extern uint32_t g_traceVerbosity;
extern bool g_enableAQM;
extern TrafficPattern g_trafficPattern;
extern bool g_adaptiveRateLoggingEnabled;
extern std::string g_traceFilter;
extern uint64_t g_tracePacketCounter;

// File streams
extern std::ofstream g_timeSeries;
extern std::ofstream g_packetEvents;
extern std::ofstream g_hopDelay;
extern std::ofstream g_adaptiveRateLog;

// Data structures
extern std::map<uint64_t, ns3::Time> g_enqueueTimestamps;

// Function declarations
uint8_t GetDscpFromItem(ns3::Ptr<const ns3::QueueDiscItem> item);
bool ShouldTrace(uint8_t dscp);
void QdEnqueueTracer(ns3::Ptr<const ns3::QueueDiscItem> item);
void QdDequeueTracer(ns3::Ptr<const ns3::QueueDiscItem> item);
void QdDropTracer(ns3::Ptr<const ns3::QueueDiscItem> item);
void QdDropTracerQD(ns3::Ptr<const ns3::QueueDiscItem> item, const char* reason);
void EdgeFogRxTracer(ns3::Ptr<const ns3::Packet> packet);
double ComputeJainsFairnessIndex(const std::vector<double>& values);
double ComputePercentile(const std::vector<double>& sorted, double percentile);
void LogTimeSeries();
void LogAdaptiveRate(double measuredDelayMs, double targetDelayMs, double hysteresisThresholdMs,
                     const std::string& action, uint32_t prevRateKbps, uint32_t newRateKbps,
                     uint32_t numFlows);
void AppendCsv(const std::string& csvPath, const std::string& scenario, uint32_t seed, uint32_t run,
               const std::string& tbfRate, double simTime,
               const std::map<uint16_t, ClassAgg>& aggByPort,
               const std::map<uint16_t, double>& jainIndexByClass);

// Queue disc factory
class QosQueueDiscFactory {
public:
  static void InstallEdgeQueueDisc(ns3::Ptr<ns3::NetDevice> dev, const QueueDiscConfig& config);
  static void InstallFogQueueDisc(ns3::Ptr<ns3::NetDevice> dev, const QueueDiscConfig& config);
};

#endif // UTILS_H