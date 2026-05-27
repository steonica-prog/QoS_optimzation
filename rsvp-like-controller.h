#ifndef RSVP_LIKE_CONTROLLER_H
#define RSVP_LIKE_CONTROLLER_H

#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/flow-monitor-module.h"
#include "simulation-config.h"
#include <map>
#include <functional>

using namespace ns3;

// ===== Flow Reservation Structure =====
struct FlowReservation
{
  uint32_t flowId;                    // Unique flow identifier
  Ptr<Application> app;               // Associated application
  uint32_t requestedBwKbps;           // Requested bandwidth (kbps)
  uint32_t allocatedBwKbps;           // Actually allocated bandwidth (kbps)
  uint16_t dstPort;                   // Destination port (traffic class)
  uint8_t priority;                   // QoS priority (higher = more important)
  Time setupTime;                     // When reservation was created
  Time lastRefresh;                   // Last refresh time (soft-state)
  Time expiryDuration;                // How long before expiry without refresh
  bool admitted;                      // Whether flow was admitted
  bool active;                        // Whether flow is currently active
  uint64_t txBytes;                   // Bytes transmitted (for rate enforcement)
  Time lastTxCheck;                   // Last time we checked tx rate
  
  // RSVP-like message tracking
  uint32_t pathMsgsSent;              // PATH messages sent (setup)
  uint32_t resvMsgsReceived;          // RESV messages received (confirmation)
  uint32_t refreshMsgsSent;           // Refresh messages sent
  
  FlowReservation()
    : flowId(0), app(nullptr), requestedBwKbps(0), allocatedBwKbps(0),
      dstPort(0), priority(0), setupTime(Seconds(0)), lastRefresh(Seconds(0)),
      expiryDuration(Seconds(30)), admitted(false), active(false),
      txBytes(0), lastTxCheck(Seconds(0)),
      pathMsgsSent(0), resvMsgsReceived(0), refreshMsgsSent(0)
  {}
};

// ===== Admission Control Result =====
enum class AdmissionResult
{
  ADMITTED,           // Flow accepted with full bandwidth
  ADMITTED_REDUCED,   // Flow accepted with reduced bandwidth
  REJECTED_NO_CAPACITY, // Rejected - no bandwidth available
  REJECTED_PRIORITY,    // Rejected - lower priority than existing flows
  REJECTED_POLICY       // Rejected - policy violation
};

// ===== RSVP-Like IntServLite Controller =====
class RSVPLikeController
{
public:
  // Admission control callback type
  using AdmissionCallback = std::function<void(uint32_t flowId, AdmissionResult result, uint32_t allocatedKbps)>;

  // Initialize the controller
  static void Init(Ptr<FlowMonitor> monitor, Ptr<Ipv4FlowClassifier> classifier,
                   uint32_t totalCapacityKbps, double refreshIntervalSec = 5.0,
                   double expiryDurationSec = 30.0, double monitorIntervalSec = 0.5);

  // ===== RSVP PATH Message: Request a reservation =====
  static AdmissionResult RequestReservation(Ptr<Application> app, uint16_t dstPort,
                                            uint32_t requestedKbps,
                                            AdmissionCallback callback = nullptr);
  
  // ===== RSVP Refresh: Maintain soft-state reservation =====
  static bool RefreshReservation(uint32_t flowId);
  
  // ===== RSVP TEAR: Release reservation =====
  static void ReleaseReservation(uint32_t flowId);
  
  // ===== Query flow state =====
  static bool IsFlowAdmitted(uint32_t flowId);
  static uint32_t GetFlowAllocatedBw(uint32_t flowId);
  
  // ===== Statistics =====
  static void PrintStatistics();
  
  // Get reference to all flows (for external analysis)
  static const std::map<uint32_t, FlowReservation>& GetFlows();

  // Get total reserved bandwidth for a traffic class (by port)
  static uint32_t GetClassReserved(uint16_t port)
  {
    auto it = m_reservedByClass.find(port);
    return (it != m_reservedByClass.end()) ? it->second : 0;
  }
  
private:
  // ===== Admission Control Logic =====
  static AdmissionResult PerformAdmissionControl(FlowReservation& flow);
  static bool CanPreemptForHigherPriority(const FlowReservation& newFlow);
  static void PreemptLowerPriorityFlows(const FlowReservation& newFlow);
  static uint32_t GetTotalReserved();
  static uint8_t GetClassPriority(uint16_t port);
  
  // ===== Apply rate to application =====
  static void ApplyFlowRate(FlowReservation& flow);
  
  // ===== Periodic monitoring and soft-state expiry =====
  static void PeriodicMonitor();
  
  // ===== Per-flow rate monitoring and enforcement =====
  static void MonitorFlowRates();

  // Static members
  static Ptr<FlowMonitor> m_monitor;
  static Ptr<Ipv4FlowClassifier> m_classifier;
  static uint32_t m_totalCapacityKbps;
  static Time m_refreshInterval;
  static Time m_defaultExpiry;
  static Time m_monitorInterval;
  static uint32_t m_nextFlowId;
  static std::map<uint32_t, FlowReservation> m_flows;
  static std::map<uint16_t, uint32_t> m_reservedByClass;
  static std::map<uint16_t, uint32_t> m_maxCapacityByClass;
  static std::map<uint16_t, uint8_t> m_priorityByClass;
};

#endif // RSVP_LIKE_CONTROLLER_H