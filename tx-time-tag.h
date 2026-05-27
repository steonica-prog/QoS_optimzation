#ifndef TX_TIME_TAG_H
#define TX_TIME_TAG_H

#include "ns3/core-module.h"
#include "ns3/tag.h"

using namespace ns3;

// Byte-level tag to capture tx timestamp for per-hop delay
class TxTimeTag : public Tag
{
public:
  TxTimeTag() = default;
  explicit TxTimeTag(Time t) : m_time(t) {}
  static TypeId GetTypeId()
  {
    static TypeId tid = TypeId("TxTimeTag")
                           .SetParent<Tag>()
                           .AddConstructor<TxTimeTag>();
    return tid;
  }
  TypeId GetInstanceTypeId() const override { return GetTypeId(); }
  uint32_t GetSerializedSize() const override { return 8; }
  void Serialize(TagBuffer i) const override { i.WriteU64(m_time.GetNanoSeconds()); }
  void Deserialize(TagBuffer i) override { m_time = NanoSeconds(i.ReadU64()); }
  void Print(std::ostream &os) const override { os << m_time.GetSeconds(); }
  Time GetTime() const { return m_time; }
private:
  Time m_time{Seconds(0)};
};

#endif // TX_TIME_TAG_H