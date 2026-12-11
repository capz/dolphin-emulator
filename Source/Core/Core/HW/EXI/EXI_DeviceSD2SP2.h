// Copyright 2026 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <array>
#include <deque>
#include <span>
#include <utility>

#include "Common/ChunkFile.h"
#include "Common/IOFile.h"
#include "Core/Config/MainSettings.h"
#include "Core/HW/EXI/EXI_Device.h"

namespace ExpansionInterface
{
class CEXISD2SP2 final : public IEXIDevice
{
public:
  explicit CEXISD2SP2(Core::System& system)
      : IEXIDevice(system), m_image(Config::Get(Config::MAIN_SD2SP2_IMAGE), "r+b")
  {
    if (m_image.IsOpen())
    {
      const auto size = m_image.GetSize();
      if (size % (512 * 1024) == 0 && size <= (1ULL << 41))
        m_sectors = size / 512;
    }
  }

  bool IsPresent() const override { return m_sectors != 0; }

  void ImmReadWrite(u32& data, u32 size) override
  {
    u32 result = 0;
    for (u32 i = 0; i < size; ++i)
    {
      const u32 shift = 24 - i * 8;
      u8 byte = data >> shift;
      TransferByte(byte);
      result |= u32(byte) << shift;
    }
    data = result;
  }

  // libogc releases CS between the command, response and data phases.
  void SetCS(int cs) override
  {
    if (!cs)
      m_command_size = 0;
  }

  void DoState(PointerWrap& p) override
  {
    p.Do(m_crc_enabled);
    p.Do(m_idle);
    p.Do(m_app);
    p.Do(m_command);
    p.Do(m_command_size);
    p.Do(m_reply);
    p.Do(m_mode);
    p.Do(m_sector);
    p.Do(m_write);
    p.Do(m_write_pos);
  }

private:
  enum class Mode { None, ReadMultiple, WriteSingle, WriteMultiple };

  static u8 CRC7Byte(std::span<const u8> data)
  {
    u8 crc = 0;
    for (u8 byte : data)
    {
      crc ^= byte;
      for (int bit = 0; bit < 8; ++bit)
        crc = (crc << 1) ^ ((crc & 0x80) ? 0x12 : 0);
    }
    return crc | 1;
  }

  static u16 CRC16(std::span<const u8> data)
  {
    u16 crc = 0;
    for (u8 byte : data)
    {
      crc ^= u16(byte) << 8;
      for (int i = 0; i < 8; ++i)
        crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
    }
    return crc;
  }

  void QueueData(std::span<const u8> data)
  {
    m_reply.push_back(0xfe);
    m_reply.insert(m_reply.end(), data.begin(), data.end());
    const u16 crc = CRC16(data);
    m_reply.push_back(crc >> 8);
    m_reply.push_back(static_cast<u8>(crc));
  }

  bool SeekSector()
  {
    return m_sector < m_sectors && m_image.Seek(m_sector * 512, File::SeekOrigin::Begin);
  }

  void ReadBlock()
  {
    std::array<u8, 512> block;
    if (!SeekSector() || !m_image.ReadBytes(block.data(), block.size()))
    {
      m_reply.push_back(0x09);
      m_mode = Mode::None;
      return;
    }
    QueueData(block);
    ++m_sector;
  }

  void RunCommand()
  {
    const u8 cmd = m_command[0] & 63;
    const u32 arg = (u32(m_command[1]) << 24) | (u32(m_command[2]) << 16) |
                    (u32(m_command[3]) << 8) | m_command[4];
    const bool app = std::exchange(m_app, false);
    m_reply.clear();
    m_reply.push_back(m_idle ? 1 : 0);

    if ((m_crc_enabled || cmd == 0 || cmd == 8) &&
        CRC7Byte(std::span(m_command).first<5>()) != m_command.back())
    {
      m_reply.front() |= 0x08;
      return;
    }

    switch (cmd)
    {
    case 0:
      m_crc_enabled = false;
      m_idle = true;
      m_mode = Mode::None;
      m_write_pos = -1;
      m_reply.front() = 1;
      break;
    case 8:
      m_reply.insert(m_reply.end(), {0, 0, m_command[3], m_command[4]});
      break;
    case 55:
      m_app = true;
      break;
    case 41:
      if (!app)
        m_reply.front() |= 4;
      else
      {
        m_idle = false;
        m_reply.front() = 0;
      }
      break;
    case 59:
      m_crc_enabled = (arg & 1) != 0;
      break;
    case 58:
      m_reply.insert(m_reply.end(), {static_cast<u8>(m_idle ? 0 : 0xc0), 0xff, 0x80, 0});
      break;
    case 9:
    case 10:
    {
      std::array<u8, 16> reg{};
      if (cmd == 9)
      {
        const u32 capacity = static_cast<u32>(m_sectors / 1024 - 1);
        reg = {0x40, 0x0e, 0, 0x32, 0x1b, 0x59, 0, static_cast<u8>(capacity >> 16),
               static_cast<u8>(capacity >> 8), static_cast<u8>(capacity), 0x7f, 0x80, 0x0a, 0x40};
      }
      else
        reg = {1, 'D', 'L', 'S', 'D', '2', 'S', 'P', 0x10, 0, 0, 0, 1, 1, 0x81};
      reg.back() = CRC7Byte(std::span(reg).first<15>());
      QueueData(reg);
      break;
    }
    case 12:
      m_mode = Mode::None;
      m_reply.push_front(0xff);
      break;
    case 13:
      m_reply.push_back(0);
      if (app)
        QueueData(std::array<u8, 64>{});

      break;
    case 16:
      if (arg != 512)
        m_reply.front() |= 0x40;
      break;
    case 23:
      if (!app)
        m_reply.front() |= 4;
      break;
    case 17:
    case 18:
    case 24:
    case 25:
      if (m_idle || arg >= m_sectors)
      {
        m_reply.front() |= 0x20;
        break;
      }
      m_sector = arg;
      if (cmd == 17 || cmd == 18)
      {
        m_mode = cmd == 18 ? Mode::ReadMultiple : Mode::None;
        ReadBlock();
      }
      else
        m_mode = cmd == 25 ? Mode::WriteMultiple : Mode::WriteSingle;
      break;
    default:
      m_reply.front() |= 4;
    }
  }

  void TransferByte(u8& byte) override
  {
    const u8 input = std::exchange(byte, 0xff);
    if (!IsPresent())
      return;

    if (m_write_pos >= 0)
    {
      m_write[m_write_pos++] = input;
      if (m_write_pos == static_cast<int>(m_write.size()))
      {
        const u16 received_crc = (u16(m_write[512]) << 8) | m_write[513];
        if (m_crc_enabled && CRC16(std::span(m_write).first<512>()) != received_crc)
        {
          m_reply.push_back(0x0b);
          m_write_pos = -1;
          return;
        }
        const bool ok = SeekSector() && m_image.WriteBytes(m_write.data(), 512) && m_image.Flush();
        m_reply.push_back(ok ? 0x05 : 0x0d);
        m_reply.push_back(0);
        ++m_sector;
        m_write_pos = -1;
        if (m_mode == Mode::WriteSingle)
          m_mode = Mode::None;
      }
      return;
    }

    if (m_command_size || (input & 0xc0) == 0x40)
    {
      m_command[m_command_size++] = input;
      if (m_command_size == m_command.size())
      {
        m_command_size = 0;
        RunCommand();
      }
      return;
    }

    if (m_reply.empty() && m_mode == Mode::ReadMultiple)
      ReadBlock();
    if (!m_reply.empty())
    {
      byte = m_reply.front();
      m_reply.pop_front();
      return;
    }
    if ((m_mode == Mode::WriteMultiple && input == 0xfc) ||
        (m_mode == Mode::WriteSingle && input == 0xfe))
      m_write_pos = 0;
    else if (m_mode == Mode::WriteMultiple && input == 0xfd)
      m_mode = Mode::None;
  }

  File::IOFile m_image;
  u64 m_sectors = 0;
  u64 m_sector = 0;
  Mode m_mode = Mode::None;
  bool m_crc_enabled = false;
  bool m_idle = true;
  bool m_app = false;
  std::array<u8, 6> m_command{};
  size_t m_command_size = 0;
  std::deque<u8> m_reply;
  std::array<u8, 514> m_write{};
  int m_write_pos = -1;
};
}  // namespace ExpansionInterface
