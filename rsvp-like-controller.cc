#include <ns3/log.h>
#include <ns3/flow-monitor-module.h>
#include <ns3/network-module.h>
#include <ns3/internet-module.h>
#include "rsvp-like-controller.h"
#include "udp-cbr-app.h"
#include "simulation-config.h"

NS_LOG_COMPONENT_DEFINE("RSVPLikeController");

// Static member definitions
Ptr<FlowMonitor> RSVPLikeController::m_monitor = nullptr;
Ptr<Ipv4FlowClassifier> RSVPLikeController::m_classifier = nullptr;
uint32_t RSVPLikeController::m_totalCapacityKbps = 512;
Time RSVPLikeController::m_refreshInterval = Seconds(5.0);
Time RSVPLikeController::m_defaultExpiry = Seconds(30.0);
Time RSVPLikeController::m_monitorInterval = Seconds(0.5);
uint32_t RSVPLikeController::m_nextFlowId = 1;
std::map<uint32_t, FlowReservation> RSVPLikeController::m_flows;
std::map<uint16_t, uint32_t> RSVPLikeController::m_reservedByClass;
std::map<uint16_t, uint32_t> RSVPLikeController::m_maxCapacityByClass;
std::map<uint16_t, uint8_t> RSVPLikeController::m_priorityByClass;

void RSVPLikeController::Init(Ptr<FlowMonitor> monitor, Ptr<Ipv4FlowClassifier> classifier,
                              uint32_t totalCapacityKbps, double refreshIntervalSec,
                              double expiryDurationSec, double monitorIntervalSec)
{
  m_monitor = monitor;
  m_classifier = classifier;
  m_totalCapacityKbps = totalCapacityKbps;
  m_refreshInterval = Seconds(refreshIntervalSec);
  m_defaultExpiry = Seconds(expiryDurationSec);
  m_monitorInterval = Seconds(monitorIntervalSec);
  m_nextFlowId = 1;
  m_flows.clear();
  m_reservedByClass.clear();
  
  // Reserve baseline capacity per class (configurable)
  m_maxCapacityByClass[VOICE_PORT] = totalCapacityKbps * 40 / 100;  // 40% for Voice
  m_maxCapacityByClass[VIDEO_PORT] = totalCapacityKbps * 30 / 100;  // 30% for Video
  m_maxCapacityByClass[BG_PORT]    = totalCapacityKbps * 20 / 100;  // 20% for Background
  m_maxCapacityByClass[BULK_PORT]  = totalCapacityKbps * 10 / 100;  // 10% for Bulk
  
  // Priority levels (higher = more important, used in preemption)
  m_priorityByClass[VOICE_PORT] = 4;
  m_priorityByClass[VIDEO_PORT] = 3;
  m_priorityByClass[BG_PORT]    = 2;
  m_priorityByClass[BULK_PORT]  = 1;
  
  NS_LOG_INFO("RSVPLikeController: Initialized with " << totalCapacityKbps << " kbps total capacity");
  NS_LOG_INFO("  Voice(EF): max " << m_maxCapacityByClass[VOICE_PORT] << " kbps, priority " << m_priorityByClass[VOICE_PORT]);
  NS_LOG_INFO("  Video(AF41): max " << m_maxCapacityByClass[VIDEO_PORT] << " kbps, priority " << m_priorityByClass[VIDEO_PORT]);
  NS_LOG_INFO("  Background(AF11): max " << m_maxCapacityByClass[BG_PORT] << " kbps, priority " << m_priorityByClass[BG_PORT]);
  NS_LOG_INFO("  Bulk(BE): max " << m_maxCapacityByClass[BULK_PORT] << " kbps, priority " << m_priorityByClass[BULK_PORT]);
  
  // Schedule periodic monitoring and expiry check
  Simulator::Schedule(m_monitorInterval, &RSVPLikeController::PeriodicMonitor);
}

AdmissionResult RSVPLikeController::RequestReservation(Ptr<Application> app, uint16_t dstPort,
                                                       uint32_t requestedKbps,
                                                       AdmissionCallback callback)
{
  FlowReservation flow;
  flow.flowId = m_nextFlowId++;
  flow.app = app;
  flow.dstPort = dstPort;
  flow.requestedBwKbps = requestedKbps;
  flow.priority = GetClassPriority(dstPort);
  flow.setupTime = Simulator::Now();
  flow.lastRefresh = Simulator::Now();
  flow.expiryDuration = m_defaultExpiry;
  flow.pathMsgsSent = 1;
  flow.lastTxCheck = Simulator::Now();
  
  NS_LOG_INFO("[RSVP] t=" << Simulator::Now().GetSeconds() << "s: PATH message from flow " 
              << flow.flowId << " requesting " << requestedKbps << " kbps for port " << dstPort);
  
  // ===== Admission Control Decision =====
  AdmissionResult result = PerformAdmissionControl(flow);
  
  if (result == AdmissionResult::ADMITTED || result == AdmissionResult::ADMITTED_REDUCED)
  {
    flow.admitted = true;
    flow.active = true;
    flow.resvMsgsReceived = 1;
    
    // Update reserved capacity
    m_reservedByClass[dstPort] += flow.allocatedBwKbps;
    
    // Store flow
    m_flows[flow.flowId] = flow;
    
    NS_LOG_INFO("[RSVP] t=" << Simulator::Now().GetSeconds() << "s: RESV message - flow " 
                << flow.flowId << " ADMITTED with " << flow.allocatedBwKbps << " kbps"
                << (result == AdmissionResult::ADMITTED_REDUCED ? " (reduced from requested)" : ""));
    
    // Apply rate to application
    ApplyFlowRate(flow);
  }
  else
  {
    flow.admitted = false;
    flow.active = false;
    flow.allocatedBwKbps = 0;
    
    // Store rejected flow for statistics
    m_flows[flow.flowId] = flow;
    
    std::string rejectReason = (result == AdmissionResult::REJECTED_NO_CAPACITY) ? "NO_CAPACITY" :
                               (result == AdmissionResult::REJECTED_PRIORITY) ? "PRIORITY" : "POLICY";
    NS_LOG_INFO("[RSVP] t=" << Simulator::Now().GetSeconds() << "s: RESV-ERR - flow " 
                << flow.flowId << " REJECTED (" << rejectReason << ")");
  }
  
  // Invoke callback if provided
  if (callback)
  {
    callback(flow.flowId, result, flow.allocatedBwKbps);
  }
  
  return result;
}

bool RSVPLikeController::RefreshReservation(uint32_t flowId)
{
  auto it = m_flows.find(flowId);
  if (it == m_flows.end())
  {
    NS_LOG_WARN("[RSVP] Refresh failed - flow " << flowId << " not found");
    return false;
  }
  
  FlowReservation& flow = it->second;
  if (!flow.admitted || !flow.active)
  {
    NS_LOG_WARN("[RSVP] Refresh failed - flow " << flowId << " not active");
    return false;
  }
  
  flow.lastRefresh = Simulator::Now();
  flow.refreshMsgsSent++;
  
  NS_LOG_DEBUG("[RSVP] t=" << Simulator::Now().GetSeconds() << "s: Refresh for flow " 
               << flowId << " (refresh #" << flow.refreshMsgsSent << ")");
  
  return true;
}

void RSVPLikeController::ReleaseReservation(uint32_t flowId)
{
  auto it = m_flows.find(flowId);
  if (it == m_flows.end())
  {
    return;
  }
  
  FlowReservation& flow = it->second;
  if (flow.admitted && flow.active)
  {
    m_reservedByClass[flow.dstPort] -= flow.allocatedBwKbps;
    flow.active = false;
    
    NS_LOG_INFO("[RSVP] t=" << Simulator::Now().GetSeconds() << "s: TEAR from flow " 
                << flowId << " - released " << flow.allocatedBwKbps << " kbps on port " << flow.dstPort);
  }
}

bool RSVPLikeController::IsFlowAdmitted(uint32_t flowId)
{
  auto it = m_flows.find(flowId);
  return (it != m_flows.end()) && it->second.admitted && it->second.active;
}

uint32_t RSVPLikeController::GetFlowAllocatedBw(uint32_t flowId)
{
  auto it = m_flows.find(flowId);
  if (it != m_flows.end() && it->second.admitted)
  {
    return it->second.allocatedBwKbps;
  }
  return 0;
}

void RSVPLikeController::PrintStatistics()
{
  uint32_t admitted = 0, rejected = 0, expired = 0;
  uint32_t totalReserved = 0;
  
  for (const auto& kv : m_flows)
  {
    const FlowReservation& f = kv.second;
    if (f.admitted && f.active) { admitted++; totalReserved += f.allocatedBwKbps; }
    else if (f.admitted && !f.active) { expired++; }
    else { rejected++; }
  }
  
  NS_LOG_INFO("===== RSVPLikeController Statistics =====");
  NS_LOG_INFO("Total flows registered: " << m_flows.size());
  NS_LOG_INFO("Currently admitted: " << admitted << " (" << totalReserved << " kbps reserved)");
  NS_LOG_INFO("Rejected: " << rejected);
  NS_LOG_INFO("Expired: " << expired);
  NS_LOG_INFO("Capacity utilization: " << (100.0 * totalReserved / m_totalCapacityKbps) << "%");
  
  for (const auto& kv : m_reservedByClass)
  {
    uint32_t maxCap = m_maxCapacityByClass[kv.first];
    NS_LOG_INFO("  Port " << kv.first << ": " << kv.second << "/" << maxCap << " kbps");
  }
  NS_LOG_INFO("==========================================");
}

const std::map<uint32_t, FlowReservation>& RSVPLikeController::GetFlows()
{
  return m_flows;
}

AdmissionResult RSVPLikeController::PerformAdmissionControl(FlowReservation& flow)
{
  uint32_t classReserved = m_reservedByClass[flow.dstPort];
  uint32_t classMax = m_maxCapacityByClass[flow.dstPort];
  
  // Check class-specific capacity
  if (classReserved + flow.requestedBwKbps <= classMax)
  {
    // Full request can be satisfied within class allocation
    flow.allocatedBwKbps = flow.requestedBwKbps;
    return AdmissionResult::ADMITTED;
  }
  
  // Check if we can partially satisfy (reduced allocation)
  uint32_t available = (classMax > classReserved) ? (classMax - classReserved) : 0;
  if (available > 0)
  {
    // Allocate what's available
    flow.allocatedBwKbps = available;
    return AdmissionResult::ADMITTED_REDUCED;
  }
  
  // Check if we can preempt lower priority flows
  if (CanPreemptForHigherPriority(flow))
  {
    PreemptLowerPriorityFlows(flow);
    flow.allocatedBwKbps = flow.requestedBwKbps;
    return AdmissionResult::ADMITTED;
  }
  
  // No capacity available — strict enforcement (no bandwidth borrowing)
  // This ensures IntServLite actually rejects excess flows, differentiating
  // it from DiffServ which has no admission control at all.
  return AdmissionResult::REJECTED_NO_CAPACITY;
}

bool RSVPLikeController::CanPreemptForHigherPriority(const FlowReservation& newFlow)
{
  // Only preempt if new flow has higher priority
  for (const auto& kv : m_flows)
  {
    const FlowReservation& existing = kv.second;
    if (existing.active && existing.priority < newFlow.priority)
    {
      return true;
    }
  }
  return false;
}

void RSVPLikeController::PreemptLowerPriorityFlows(const FlowReservation& newFlow)
{
  uint32_t needed = newFlow.requestedBwKbps;
  uint32_t released = 0;
  
  // Find lowest priority active flows to preempt
  std::vector<uint32_t> toPreempt;
  for (auto& kv : m_flows)
  {
    FlowReservation& existing = kv.second;
    if (existing.active && existing.priority < newFlow.priority && released < needed)
    {
      toPreempt.push_back(existing.flowId);
      released += existing.allocatedBwKbps;
    }
  }
  
  for (uint32_t fid : toPreempt)
  {
    NS_LOG_INFO("[RSVP] PREEMPT: Flow " << fid << " preempted for higher priority flow");
    ReleaseReservation(fid);
  }
}

uint32_t RSVPLikeController::GetTotalReserved()
{
  uint32_t total = 0;
  for (const auto& kv : m_reservedByClass)
  {
    total += kv.second;
  }
  return total;
}

uint8_t RSVPLikeController::GetClassPriority(uint16_t port)
{
  auto it = m_priorityByClass.find(port);
  return (it != m_priorityByClass.end()) ? it->second : 0;
}

void RSVPLikeController::ApplyFlowRate(FlowReservation& flow)
{
  if (!flow.app) return;
  
  std::string rateStr = KbpsStr(flow.allocatedBwKbps);
  
  // Try UdpCbrApp
  Ptr<UdpCbrApp> cbrApp = flow.app->GetObject<UdpCbrApp>();
  if (cbrApp)
  {
    cbrApp->SetRate(DataRate(rateStr));
    NS_LOG_DEBUG("[RSVP] Applied rate " << flow.allocatedBwKbps << " kbps to UdpCbrApp");
    return;
  }
  
  // Try OnOffApplication
  Ptr<OnOffApplication> onoffApp = flow.app->GetObject<OnOffApplication>();
  if (onoffApp)
  {
    onoffApp->SetAttribute("DataRate", StringValue(rateStr));
    NS_LOG_DEBUG("[RSVP] Applied rate " << flow.allocatedBwKbps << " kbps to OnOffApplication");
    return;
  }
}

void RSVPLikeController::PeriodicMonitor()
{
  Time now = Simulator::Now();
  
  // Check for expired reservations (soft-state)
  std::vector<uint32_t> expiredFlows;
  for (auto& kv : m_flows)
  {
    FlowReservation& flow = kv.second;
    if (flow.admitted && flow.active)
    {
      Time sinceRefresh = now - flow.lastRefresh;
      if (sinceRefresh > flow.expiryDuration)
      {
        expiredFlows.push_back(flow.flowId);
        NS_LOG_INFO("[RSVP] t=" << now.GetSeconds() << "s: Flow " << flow.flowId 
                      << " EXPIRED (no refresh for " << sinceRefresh.GetSeconds() << "s)");
      }
    }
  }
  
  // Release expired reservations
  for (uint32_t fid : expiredFlows)
  {
    ReleaseReservation(fid);
  }
  
  // NOTE: MonitorFlowRates() disabled — its O(n^2) nested loop over
  // RSVP flows × FlowMonitor flows causes simulation stalling at scale
  // (8+ edges). Admission control at setup time is sufficient for
  // bandwidth enforcement; the queue disc token rates guarantee it.
  
  // Reschedule (soft-state expiry check only)
  Simulator::Schedule(m_monitorInterval, &RSVPLikeController::PeriodicMonitor);
}

void RSVPLikeController::MonitorFlowRates()
{
  FlowMonitor::FlowStatsContainer stats = m_monitor->GetFlowStats();
  
  for (auto& flowKv : m_flows)
  {
    FlowReservation& flow = flowKv.second;
    if (!flow.admitted || !flow.active) continue;
    
    // Find matching FlowMonitor flow
    for (const auto& statKv : stats)
    {
      Ipv4FlowClassifier::FiveTuple t = m_classifier->FindFlow(statKv.first);
      if (t.destinationPort != flow.dstPort) continue;
      
      const FlowMonitor::FlowStats& st = statKv.second;
      Time duration = Simulator::Now() - flow.lastTxCheck;
      if (duration.GetSeconds() > 0.1)
      {
        uint64_t bytesSent = st.txBytes - flow.txBytes;
        double actualKbps = (bytesSent * 8.0) / (duration.GetSeconds() * 1000.0);
        
        // Check if flow is exceeding allocated bandwidth
        if (actualKbps > flow.allocatedBwKbps * 1.2)  // 20% tolerance
        {
          NS_LOG_WARN("[RSVP] Flow " << flow.flowId << " exceeding allocation: "
                      << actualKbps << " kbps > " << flow.allocatedBwKbps << " kbps (allocated)");
          // Enforce by reducing application rate
          ApplyFlowRate(flow);
        }
        
        flow.txBytes = st.txBytes;
        flow.lastTxCheck = Simulator::Now();
      }
      break;  // Found matching flow
    }
  }
}