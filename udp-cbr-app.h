#ifndef UDP_CBR_APP_H
#define UDP_CBR_APP_H

#include <ns3/core-module.h>
#include <ns3/network-module.h>
#include <ns3/applications-module.h>

namespace ns3 {

class UdpCbrApp : public Application
{
public:
  static TypeId GetTypeId(void);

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

protected:
  virtual void DoDispose() override;

private:
  virtual void StartApplication();
  virtual void StopApplication();
  void SendPacket();
  void SendRSVPRefresh();

  Address m_remote;
  DataRate m_rate;
  DataRate m_requestedRate;
  uint32_t m_pktSize;
  uint8_t m_tos;
  uint8_t m_priority;
  EventId m_nextTx;
  EventId m_refreshEvent;
  Ptr<Socket> m_socket;
  bool m_admitted = false;
  uint32_t m_flowId = 0;
  bool m_running = false;
  bool m_rsvpEnabled = false;
  Time m_refreshInterval;

  // Pre-allocated RNG objects for traffic patterns (avoid per-packet allocation)
  Ptr<ExponentialRandomVariable> m_poissonRv;
  Ptr<ParetoRandomVariable> m_vbrRv;
};

} // namespace ns3

#endif // UDP_CBR_APP_H
