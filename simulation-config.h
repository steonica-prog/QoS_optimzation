#ifndef SIMULATION_CONFIG_H
#define SIMULATION_CONFIG_H

#include <string>
#include <iostream>
#include <sstream>
#include <ns3/data-rate.h>

enum class Scenario
{
  Baseline,
  DiffServ,
  IntServLite,  // Lightweight IntServ: RSVP-like signaling + admission control
  Hybrid,       // DiffServ queuing + IntServLite admission + ML-augmented multi-class predictive QoS control
  PIOnly        // DiffServ queuing + IntServLite admission + PI feedback only (no ML, no confidence gate)
};

enum class TrafficPattern { CBR, VBR, Poisson };

// Top-level fixed ports for traffic classes (4-class DiffServ scheme)
static const uint16_t VOICE_PORT = 5000; // UDP Voice (EF, DSCP 46)
static const uint16_t VIDEO_PORT = 5001; // UDP Video (AF41, DSCP 34)
static const uint16_t BG_PORT    = 5002; // UDP Background (AF11, DSCP 10)
static const uint16_t BULK_PORT  = 5003; // TCP Bulk (BE/DF, DSCP 0)

// DSCP values for traffic classes (centralized to avoid magic numbers)
static const uint8_t DSCP_EF   = 46;  // Expedited Forwarding (Voice)
static const uint8_t DSCP_AF41 = 34;  // Assured Forwarding 41 (Video)
static const uint8_t DSCP_AF11 = 10;  // Assured Forwarding 11 (Background)
static const uint8_t DSCP_BE   = 0;   // Best Effort / Default

// Priority values for socket and queue classification
static const uint8_t PRIO_EF   = 7;   // Highest priority for EF
static const uint8_t PRIO_AF41 = 5;   // High priority for AF41
static const uint8_t PRIO_AF11 = 3;   // Medium priority for AF11
static const uint8_t PRIO_BE   = 1;   // Low priority for BE

// Runtime tracing toggle (controlled via CLI)
extern bool g_enableTracing;

// DSCP classification: when true, use port-based fallback if DSCP is missing/zero
// Set to false for strict DiffServ experiments
extern bool g_enableDscpPortFallback;

// Objective 8: Trace filtering and sampling globals
extern std::string g_traceFilter;  // Filter: all|ef|af|be|none
extern uint32_t g_traceSampleRate;      // Sample every Nth packet
extern uint32_t g_traceVerbosity;       // 0=quiet, 1=normal, 2=verbose
extern uint64_t g_tracePacketCounter;   // Global packet counter for sampling

// Objective 7: AQM configuration globals
extern bool g_enableAQM;
extern std::string g_aqmMode;  // none|red|wred

// Run metadata for CSV reproducibility (set in main, used by trace callbacks)
extern std::string g_scenarioStr;
extern uint32_t g_seed;
extern uint32_t g_run;
extern uint32_t g_numEdges;
extern uint32_t g_numFogs;

// Traffic pattern: CBR (constant), VBR (exponential), Poisson
extern TrafficPattern g_trafficPattern;
extern std::string g_outDir;

// Adaptive Rate Controller logging
extern std::ofstream g_adaptiveRateLog;
extern bool g_adaptiveRateLoggingEnabled;

// ================= HELPER FUNCTIONS =================
// Build rate string (e.g., "100kbps") - avoids repeated string concatenation
inline std::string KbpsStr(uint32_t kbps)
{
  return std::to_string(kbps) + "kbps";
}

// Map destination port to traffic class name
inline const char* PortToClassName(uint16_t port)
{
  switch (port)
  {
    case VOICE_PORT: return "EF";
    case VIDEO_PORT: return "AF41";
    case BG_PORT:    return "AF11";
    case BULK_PORT:  return "BE";
    default:         return "UNKNOWN";
  }
}

// ================= SIMULATION CONFIGURATION =================
// Structured configuration with validation for CLI parameters
struct SimulationConfig
{
  // Scenario
  std::string scenario{"Hybrid"};

  // Topology
  uint32_t numEdges{4};
  uint32_t numFogs{2};

  // Timing
  double simTime{60.0};
  uint32_t seed{1};
  uint32_t run{1};

  // QoS Reservations (kbps)
  // Must cover actual per-edge traffic rates × numEdges with headroom.
  // Voice=64kbps/edge, Video=500kbps/edge(ON/OFF), BG=500kbps/edge(ON/OFF)
  uint32_t efReserveKbps{600};
  uint32_t afReserveKbps{2400};
  uint32_t bgRateKbps{2000};

  // Traffic shaping
  std::string tbfRate{"2Mbps"};
  double tbfBurstTimeSec{0.1};

  // Queue sizes
  std::string edgeQMax{"10000p"};
  std::string fogQMax{"10000p"};

  // Adaptive MQ
  bool enableAdaptiveMQ{false};
  uint32_t mqTotalBytes{65536};
  double mqMinEfShare{0.25};
  double mqRebalanceInterval{1.0};

  // Tracing
  bool enableTracing{false};
  std::string traceFilter{"all"};
  uint32_t traceSampleRate{1};
  uint32_t traceVerbosity{1};
  bool dscpPortFallback{true};

  // AQM
  bool enableAQM{false};
  std::string aqmMode{"none"};

  // Output
  std::string outDir{"."};
  std::string csvName{"master_results.csv"};

  // Validation: Returns empty string if valid, error message if invalid
  std::string Validate() const
  {
    std::ostringstream err;

    // Topology bounds
    if (numEdges < 1 || numEdges > 32)
      err << "numEdges must be 1-32 (got " << numEdges << ")\n";
    if (numFogs < 1 || numFogs > 16)
      err << "numFogs must be 1-16 (got " << numFogs << ")\n";

    // Parse TBF rate for validation
    ns3::DataRate tbfDR;
    try { tbfDR = ns3::DataRate(tbfRate); }
    catch (...) { err << "Invalid tbfRate format: " << tbfRate << "\n"; }

    uint64_t tbfBps = tbfDR.GetBitRate();
    uint64_t tbfKbps = tbfBps / 1000;

    // QoS reservation consistency: EF + AF should not exceed TBF rate
    uint64_t totalReservedKbps = efReserveKbps + afReserveKbps;
    if (tbfKbps > 0 && totalReservedKbps > tbfKbps)
    {
      err << "WARNING: EF(" << efReserveKbps << ")+AF(" << afReserveKbps
          << ")=" << totalReservedKbps << " kbps exceeds TBF rate (" << tbfKbps << " kbps)\n";
    }

    // EF per edge shouldn't exceed per-edge bandwidth
    uint64_t perEdgeBwKbps = tbfKbps / std::max(1u, numEdges);
    uint64_t efPerEdge = efReserveKbps / std::max(1u, numEdges);
    if (perEdgeBwKbps > 0 && efPerEdge > perEdgeBwKbps)
    {
      err << "WARNING: EF per-edge (" << efPerEdge << " kbps) may exceed edge bandwidth\n";
    }

    // Adaptive MQ share bounds
    if (mqMinEfShare < 0.0 || mqMinEfShare > 1.0)
      err << "mqMinEfShare must be 0.0-1.0 (got " << mqMinEfShare << ")\n";

    // Scenario validation
    if (scenario != "Baseline" && scenario != "DiffServ" &&
        scenario != "IntServLite" && scenario != "Hybrid" && scenario != "PIOnly")
      err << "Invalid scenario: " << scenario << "\n";

    // AQM mode validation
    if (aqmMode != "none" && aqmMode != "red" && aqmMode != "wred")
      err << "Invalid aqmMode: " << aqmMode << " (use none|red|wred)\n";

    return err.str();
  }

  void Print() const
  {
    std::cerr << "[CONFIG] Scenario: " << scenario << ", Topology: " << numEdges << " edges, " << numFogs << " fogs\n";
    std::cerr << "[CONFIG] QoS: EF=" << efReserveKbps << "kbps, AF=" << afReserveKbps << "kbps, TBF=" << tbfRate << "\n";
    std::cerr << "[CONFIG] AdaptiveMQ: " << (enableAdaptiveMQ ? "enabled" : "disabled") << "\n";
  }
};

#endif // SIMULATION_CONFIG_H