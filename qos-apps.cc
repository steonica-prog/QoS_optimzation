// Global variable definitions (canonical definitions used by master-simulation target)
#include <map>
#include <vector>
#include "classful-tbf-queue-disc.h"
std::vector<ns3::Ptr<ClassfulTbfQueueDisc>> g_classfulQDs;
std::ofstream g_timeSeries;
std::ofstream g_packetEvents;
std::ofstream g_hopDelay;
double g_tsInterval = 1.0;
uint64_t g_eventSeq = 0;
#include "../include/udp-cbr-app.h"
#include "simulation-config.h"
#include "tx-time-tag.h"
#include <ns3/log.h>
#include <ns3/udp-socket-factory.h>
#include <ns3/core-module.h>
#include <fstream>


// Global variable definitions (must be in global namespace)
bool g_enableTracing = false;
bool g_enableDscpPortFallback = true;
std::string g_traceFilter = "all";
uint32_t g_traceSampleRate = 1;
uint32_t g_traceVerbosity = 1;
uint64_t g_tracePacketCounter = 0;
bool g_enableAQM = false;
std::string g_aqmMode = "none";
std::string g_scenarioStr = "Hybrid";
uint32_t g_seed = 1;
uint32_t g_run = 1;
TrafficPattern g_trafficPattern = TrafficPattern::CBR;
std::string g_outDir = ".";
std::ofstream g_adaptiveRateLog;
bool g_adaptiveRateLoggingEnabled = false;

namespace ns3 {
// Explicit constructor and destructor for UdpCbrApp
UdpCbrApp::UdpCbrApp() = default;
UdpCbrApp::~UdpCbrApp() = default;

NS_LOG_COMPONENT_DEFINE("UdpCbrApp");  // Log component for this file

NS_OBJECT_ENSURE_REGISTERED(UdpCbrApp);

TypeId
UdpCbrApp::GetTypeId()
{
  static TypeId tid = TypeId("ns3::UdpCbrApp")
    .SetParent<Application>()
    .SetGroupName("Applications")
    .AddConstructor<UdpCbrApp>()
    .AddAttribute("Remote", "The address of the destination",
                  AddressValue(),
                  MakeAddressAccessor(&UdpCbrApp::m_remote),
                  MakeAddressChecker())
    .AddAttribute("Rate", "The data rate to send",
                  DataRateValue(DataRate("0bps")),
                  MakeDataRateAccessor(&UdpCbrApp::m_rate),
                  MakeDataRateChecker())
    .AddAttribute("PacketSize", "The size of packets sent",
                  UintegerValue(512),
                  MakeUintegerAccessor(&UdpCbrApp::m_pktSize),
                  MakeUintegerChecker<uint32_t>())
    .AddAttribute("Tos", "The TOS value to use",
                  UintegerValue(0),
                  MakeUintegerAccessor(&UdpCbrApp::m_tos),
                  MakeUintegerChecker<uint8_t>())
    .AddAttribute("Priority", "The priority value",
                  UintegerValue(0),
                  MakeUintegerAccessor(&UdpCbrApp::m_priority),
                  MakeUintegerChecker<uint8_t>());
  return tid;
}

// === UdpCbrApp Implementation ===

void
UdpCbrApp::Setup(Address remote, DataRate rate, uint32_t pktSize, uint8_t tos, uint8_t priority)
{
  m_remote = remote;
  m_rate = rate;
  m_requestedRate = rate;  // Store original requested rate
  m_pktSize = pktSize;
  m_tos = tos;
  m_priority = priority;
}

void
UdpCbrApp::SetRate(DataRate rate)
{
  m_rate = rate;
}

DataRate
UdpCbrApp::GetRate() const
{
  return m_rate;
}

DataRate
UdpCbrApp::GetRequestedRate() const
{
  return m_requestedRate;
}

void
UdpCbrApp::EnableRSVPRegistration(bool enable, double refreshIntervalSec)
{
  m_rsvpEnabled = enable;
  m_refreshInterval = Seconds(refreshIntervalSec);
}

void
UdpCbrApp::SetFlowId(uint32_t flowId)
{
  m_flowId = flowId;
}

uint32_t
UdpCbrApp::GetFlowId() const
{
  return m_flowId;
}

bool
UdpCbrApp::IsAdmitted() const
{
  return m_admitted;
}

void
UdpCbrApp::SetAdmitted(bool admitted)
{
  m_admitted = admitted;
}

uint16_t
UdpCbrApp::GetDestinationPort() const
{
  if (InetSocketAddress::IsMatchingType(m_remote))
  {
    return InetSocketAddress::ConvertFrom(m_remote).GetPort();
  }
  return 0;
}

void
UdpCbrApp::DoDispose()
{
  m_poissonRv = nullptr;
  m_vbrRv = nullptr;
  m_socket = nullptr;
  Application::DoDispose();
}

void
UdpCbrApp::StartApplication()
{
  if (!m_socket)
  {
    m_socket = Socket::CreateSocket(GetNode(), UdpSocketFactory::GetTypeId());
    m_socket->Bind();
    m_socket->Connect(m_remote);

    m_socket->SetIpTos(m_tos);
    m_socket->SetPriority(m_priority);
  }

  m_running = true;

  // Pre-allocate RNG objects ONCE per application instance (not per-packet).
  // This avoids consuming a new RNG stream on every SendPacket() call,
  // which would corrupt other applications' random sequences over long simulations.
  if (g_trafficPattern == TrafficPattern::Poisson && !m_poissonRv)
  {
    m_poissonRv = CreateObject<ExponentialRandomVariable>();
  }
  else if (g_trafficPattern == TrafficPattern::VBR && !m_vbrRv)
  {
    m_vbrRv = CreateObject<ParetoRandomVariable>();
    m_vbrRv->SetAttribute("Shape", DoubleValue(1.5));
  }

  // If RSVP is enabled but not yet admitted, wait for admission
  if (m_rsvpEnabled && !m_admitted)
  {
    NS_LOG_INFO("[UdpCbrApp] Flow waiting for RSVP admission before sending");
    // Will start sending once SetAdmitted(true) is called and rate is set
  }

  m_nextTx = Simulator::Schedule(Seconds(0.0), &UdpCbrApp::SendPacket, this);

  // Schedule periodic RSVP refresh if enabled
  if (m_rsvpEnabled && m_flowId > 0)
  {
    m_refreshEvent = Simulator::Schedule(m_refreshInterval, &UdpCbrApp::SendRSVPRefresh, this);
  }
}

void
UdpCbrApp::StopApplication()
{
  m_running = false;
  if (m_nextTx.IsPending())
  {
    Simulator::Cancel(m_nextTx);
  }
  if (m_refreshEvent.IsPending())
  {
    Simulator::Cancel(m_refreshEvent);
  }
  if (m_socket)
  {
    m_socket->Close();
    m_socket = nullptr;
  }
}

void
UdpCbrApp::SendPacket()
{
  if (!m_running)
  {
    return;
  }

  // If RSVP enabled but not admitted, don't send (or send at minimal rate)
  if (m_rsvpEnabled && !m_admitted)
  {
    // Reschedule at a slower rate until admitted
    m_nextTx = Simulator::Schedule(Seconds(0.1), &UdpCbrApp::SendPacket, this);
    return;
  }

  // Optional application-level tracing for EF sends (verbosity >= 2 only, sampled)
  if (g_enableTracing && g_traceVerbosity >= 2 && InetSocketAddress::IsMatchingType(m_remote) &&
      InetSocketAddress::ConvertFrom(m_remote).GetPort() == VOICE_PORT)
  {
    static uint32_t efSendCount = 0;
    if (++efSendCount % g_traceSampleRate == 0)
    {
      std::cout << Simulator::Now().GetSeconds() << ": APP SEND EF node=" << GetNode()->GetId()
                << " size=" << m_pktSize << "\n";
    }
  }

  Ptr<Packet> p = Create<Packet>(m_pktSize);
  TxTimeTag tag(Simulator::Now());
  p->AddPacketTag(tag);
  m_socket->Send(p);

  // Calculate inter-arrival interval based on traffic pattern
  uint64_t rateBps = m_rate.GetBitRate();
  if (rateBps == 0)
  {
    // Rate is 0 — RSVP-rejected flow. Stop sending.
    return;
  }
  double interval = (m_pktSize * 8.0) / static_cast<double>(rateBps);

  // Traffic pattern differentiation:
  //   CBR:     Fixed interval (constant bit rate) — no randomness
  //   Poisson: Exponential inter-arrival times (memoryless arrivals)
  //   VBR:     Pareto inter-arrival times (heavy-tailed, bursty traffic)
  if (g_trafficPattern == TrafficPattern::Poisson && m_poissonRv)
  {
    // Poisson process: exponential inter-arrival times (RNG reused across packets)
    m_poissonRv->SetAttribute("Mean", DoubleValue(interval));
    m_poissonRv->SetAttribute("Bound", DoubleValue(interval * 5.0)); // Cap at 5x mean
    interval = m_poissonRv->GetValue();
  }
  else if (g_trafficPattern == TrafficPattern::VBR && m_vbrRv)
  {
    // VBR: Pareto-distributed inter-arrivals (heavier tail than exponential)
    // Produces bursty traffic with occasional long gaps — distinct from Poisson
    // Shape=1.5 gives moderate burstiness; scale set so mean ≈ interval
    // For Pareto with shape α>1: mean = scale * α / (α - 1)
    // So scale = mean * (α - 1) / α = interval * 0.5 / 1.5 = interval / 3
    double shape = 1.5;
    double scale = interval * (shape - 1.0) / shape;
    m_vbrRv->SetAttribute("Scale", DoubleValue(scale));
    m_vbrRv->SetAttribute("Bound", DoubleValue(interval * 10.0)); // Cap at 10x mean
    interval = m_vbrRv->GetValue();
    // Clamp minimum to prevent zero-length intervals
    interval = std::max(interval, 1e-6);
  }

  m_nextTx = Simulator::Schedule(Seconds(interval), &UdpCbrApp::SendPacket, this);
}

void
UdpCbrApp::SendRSVPRefresh()
{
  if (!m_running || !m_rsvpEnabled || m_flowId == 0)
  {
    return;
  }

  // This will be called by the controller's RefreshReservation
  // In a real RSVP implementation, this would send a PATH refresh message
  NS_LOG_DEBUG("[UdpCbrApp] Flow " << m_flowId << " sending RSVP refresh at t="
              << Simulator::Now().GetSeconds() << "s");

  // Reschedule next refresh
  m_refreshEvent = Simulator::Schedule(m_refreshInterval, &UdpCbrApp::SendRSVPRefresh, this);
}

} // namespace ns3