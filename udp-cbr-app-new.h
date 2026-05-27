#ifndef UDP_CBR_APP_H_NEW
#define UDP_CBR_APP_H_NEW

// Header for UdpCbrApp with QoS support
#include "ns3/applications-module.h"

namespace ns3 {

class UdpCbrApp : public Application
{
public:
  static TypeId GetTypeId();
  UdpCbrApp();
  virtual ~UdpCbrApp();
  void Setup(Address remote, DataRate rate, uint32_t pktSize, uint8_t tos, uint8_t priority);
  void SetRate(DataRate rate);
  DataRate GetRate() const;
  DataRate GetRequestedRate() const;
  void EnableRSVPRegistration(bool enable, double refreshIntervalSec);
  void SetFlowId(uint32_t flowId);
  uint32_t GetFlowId() const;
  bool IsAdmitted() const;
  void SetAdmitted(bool admitted);
  uint16_t GetDestinationPort() const;

private:
  virtual void StartApplication();
  virtual void StopApplication();
  void SendPacket();
  void SendRSVPRefresh();

  Ptr<Socket> m_socket;
  Address m_remote;
  DataRate m_rate;
  DataRate m_requestedRate;
  uint32_t m_pktSize;
  uint8_t m_tos;
  uint8_t m_priority;
  bool m_running;
  EventId m_nextTx;
  bool m_rsvpEnabled;
  bool m_admitted;
  uint32_t m_flowId;
  Time m_refreshInterval;
  EventId m_refreshEvent;
};

} // namespace ns3

#endif // UDP_CBR_APP_H_NEW