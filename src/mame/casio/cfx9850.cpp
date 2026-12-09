// license:BSD-3-Clause
// copyright-holders:Wilbert Pol
/***************************************************************************

    Driver for Casio CFX-9850

To operate:
The unit is switched off by default, you have to switch it on by pressing 'Q'.

Currently (year2011) it is on by default, the only key that works is '\'
which turns it off. After that nothing happens.

Normal operation:
- AC/ON - turns the unit on
- SHIFT + OFF - turns the unit off

The unit automatically powers off after no operation for about 6 minutes (intro/quick start, page viii).

Debugging information:
1. g 10b3 (Initialise system)
2. cs=23
3. ip= one of these: ip=d1a4,d1af,d1ba,d1c5,d1d0,d1db,d1ea,d1f9,d208,d217,
   d226,d235,d244
4. g 23108c to get a test pattern on the screen.

***************************************************************************/

#include "emu.h"
#include "cpu/hcd62121/hcd62121.h"
#include "emupal.h"
#include "osdfile.h"
#include "screen.h"

#include <deque>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <system_error>


namespace {

class cfx9850_state : public driver_device
{
public:
	cfx9850_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_video_ram(*this, "video_ram")
		, m_display_ram(*this, "display_ram")
		, m_ko_port(*this, "KO%u", 1)
		, m_ko(0)
		, m_port(0)
		, m_opt(0)
	{ }

	void cfx9850(machine_config &config);
	void ki_force_w(offs_t offset, u8 data);

	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

protected:
	required_device<hcd62121_cpu_device> m_maincpu;

private:
	required_shared_ptr<u8> m_video_ram;
	required_shared_ptr<u8> m_display_ram;
	required_ioport_array<12> m_ko_port;

	u16 m_ko;   // KO lines KO1 - KO14
	u8 m_port;  // PORT lines PORT0 - PORT7 (serial I/O)
	u8 m_opt;   // OPT lines OPT0 - OPT7 (contrast)
	u8 m_ki_matrix[12] = { }; // forced keyboard matrix for debugger tests
	bool m_ki_force = false;

	// Socket-backed test interfaces: raw link bytes on one socket, keyboard
	// and screen requests on another.  osd_file::open supports the
	// "socket.host:port" form, including the listening side.
	osd_file::ptr m_link_socket;
	osd_file::ptr m_ctrl_socket;
	bool m_link_connected = false;
	bool m_ctrl_connected = false;
	std::deque<u8> m_link_from_host;
	std::deque<u8> m_link_to_host;
	u8 m_link_rx_byte = 0;
	int m_link_rx_bit = 0;
	bool m_link_rx_active = false;
	int m_link_rx_latch = 0;
	int m_svc_rx_latch = 0;
	u16 m_link_tx_shift = 0;
	int m_link_tx_count = 0;
	u8 m_remote_matrix[12] = { };
	bool m_remote_keys = false;
	bool m_screen_request = false;
	u8 m_ctrl_buf[64] = { };
	u32 m_ctrl_len = 0;
	emu_timer *m_net_timer = nullptr;

	void net_poll(s32 param);
	void open_sockets();
	void send_ctrl(const void *data, u32 len);
	void pump_link();
	void pump_ctrl();

	void kol_w(u8 data);
	void koh_w(u8 data);
	void port_w(u8 data);
	void opt_w(u8 data);
	u8 ki_r();
	u16 serial_rx_r();
	u8 port_r();
	u8 in0_r();
	void cfx9850_palette(palette_device &palette) const;
	u32 screen_update(screen_device &screen, bitmap_ind16 &bitmap, const rectangle &cliprect);

	void cfx9850_mem(address_map &map) ATTR_COLD;
};


void cfx9850_state::cfx9850_mem(address_map &map)
{
	map(0x000000, 0x007fff).mirror(0x008000).rom();
	map(0x080000, 0x0807ff).ram().share("video_ram");
//  map(0x100000, 0x10ffff) // some memory mapped i/o???
//  map(0x110000, 0x11ffff) // some memory mapped i/o???
	map(0x200000, 0x27ffff).rom().region("bios", 0);
	map(0x400000, 0x407fff).mirror(0x008000).ram();
	map(0x600000, 0x6007ff).mirror(0xf800).ram().share("display_ram");
	// debugger hook: forced keyboard matrix for headless tests
	map(0xe10000, 0xe1000b).w(FUNC(cfx9850_state::ki_force_w));
//  map(0xe10000, 0xe1ffff) // some memory mapped i/o???
}


void cfx9850_state::kol_w(u8 data)
{
	m_ko = (m_ko & 0xff00) | data;
	logerror("KO is now %04x\n", m_ko);
}


void cfx9850_state::koh_w(u8 data)
{
	m_ko = (m_ko & 0x00ff) | (data << 8);
	logerror("KO is now %04x\n", m_ko);
}

u8 cfx9850_state::port_r()
{
	return m_port;
}

// 7------- PORT7 - RX enable?
// -6------ PORT6 - NC / CP45
// --5----- PORT5 - TX enable?
// ---4---- PORT4 - data out (see code at 2225A0)
// ----3--- PORT3 - NC / CP28
// -----2-- PORT2 - NC / CP29
// ------1- PORT1 - NC / CP30
// -------0 PORT0 - display (enable?) related? + CP31
void cfx9850_state::port_w(u8 data)
{
	u32 const pc = m_maincpu->prev_pc();
	if (pc == 0x2225de || pc == 0x270d7b)
	{
		// tx_byte writes one wire bit here: start = 1, data = ~byte,
		// two stop bits = 0, 12 writes in total.
		int const bit = (data & 0x10) ? 1 : 0;
		if (pc == 0x270d7b)
			m_svc_rx_latch = bit; // the service COM test is a local loopback
		m_link_tx_shift = (m_link_tx_shift << 1) | bit;
		m_link_tx_count++;
		if (m_link_tx_count == 12)
		{
			u8 byte = 0;
			for (int i = 0; i < 8; i++)
			{
				int wire = (m_link_tx_shift >> (10 - i)) & 1;
				byte |= (wire ^ 1) << i;
			}
			m_link_to_host.push_back(byte);
			m_link_tx_shift = 0;
			m_link_tx_count = 0;
		}
	}
	m_port = data;
	logerror("PORT is now %02x\n", m_port);
}


// 7------- OPT7 - NC / CP46
// -6------ OPT6 - NC / CP25
// --5----- OPT5 - NC / CP26
// ---4---- OPT4 - NC / CP27
// ----3--- OPT3 - contrast (TC74HC4066AFS pin 12)
// -----2-- OPT2 - contrast (TC74HC4066AFS pin 6)
// ------1- OPT1 - contrast (TC74HC4066AFS pin 5)
// -------0 OPT0 - contrast (TC74HC4066AFS pin 13)
void cfx9850_state::opt_w(u8 data)
{
	m_opt = data;
	logerror("OPT is now %02x\n", m_opt);
}


void cfx9850_state::ki_force_w(offs_t offset, u8 data)
{
	if (offset < 12)
	{
		m_ki_matrix[offset] = data;
		m_ki_force = true;
	}
}


void cfx9850_state::machine_start()
{
	open_sockets();
	m_net_timer = timer_alloc(FUNC(cfx9850_state::net_poll), this);
	m_net_timer->adjust(attotime::from_msec(1), 0, attotime::from_msec(1));
}


void cfx9850_state::machine_reset()
{
	m_link_from_host.clear();
	m_link_to_host.clear();
	m_link_rx_active = false;
	m_link_rx_bit = 0;
	m_link_rx_latch = 0;
	m_link_tx_shift = 0;
	m_link_tx_count = 0;
	m_ctrl_len = 0;
	m_screen_request = false;
}


static std::string cfx_socket_path(char const *env, char const *def)
{
	char const *port = std::getenv(env);
	return std::string("socket.127.0.0.1:") + (port ? port : def);
}


void cfx9850_state::open_sockets()
{
	std::uint64_t size = 0;
	if (!m_link_socket)
	{
		auto err = osd_file::open(cfx_socket_path("CFX9850_LINK_PORT", "9850"),
				OPEN_FLAG_READ | OPEN_FLAG_WRITE | OPEN_FLAG_CREATE, m_link_socket, size);
		if (err)
			logerror("cfx9850: link socket: %s\n", err.message());
	}
	if (!m_ctrl_socket)
	{
		auto err = osd_file::open(cfx_socket_path("CFX9850_CTRL_PORT", "9851"),
				OPEN_FLAG_READ | OPEN_FLAG_WRITE | OPEN_FLAG_CREATE, m_ctrl_socket, size);
		if (err)
			logerror("cfx9850: ctrl socket: %s\n", err.message());
	}
}


void cfx9850_state::pump_link()
{
	if (!m_link_socket)
		return;

	u8 buf[256];
	u32 actual = 0;
	auto err = m_link_socket->read(buf, 0, sizeof(buf), actual);
	if (!err)
	{
		if (actual)
		{
			for (u32 i = 0; i < actual; i++)
				m_link_from_host.push_back(buf[i]);
		}
		else if (m_link_connected)
		{
			// The peer closed the connection; start listening again.
			m_link_socket.reset();
			m_link_connected = false;
		}
		else
		{
			m_link_connected = true;
		}
	}
	else if (err != std::errc::operation_would_block)
	{
		m_link_socket.reset();
		m_link_connected = false;
	}

	if (m_link_socket && m_link_connected)
	{
		while (!m_link_to_host.empty())
		{
			u8 b = m_link_to_host.front();
			u32 wrote = 0;
			auto werr = m_link_socket->write(&b, 0, 1, wrote);
			if (!werr && wrote == 1)
			{
				m_link_to_host.pop_front();
			}
			else if (werr == std::errc::operation_would_block)
			{
				break;
			}
			else
			{
				m_link_socket.reset();
				m_link_connected = false;
				break;
			}
		}
	}
}


void cfx9850_state::pump_ctrl()
{
	if (!m_ctrl_socket)
		return;

	u8 buf[256];
	u32 actual = 0;
	auto err = m_ctrl_socket->read(buf, 0, sizeof(buf), actual);
	if (!err)
	{
		if (actual)
		{
			for (u32 i = 0; i < actual && m_ctrl_len < sizeof(m_ctrl_buf); i++)
				m_ctrl_buf[m_ctrl_len++] = buf[i];
		}
		else if (m_ctrl_connected)
		{
			m_ctrl_socket.reset();
			m_ctrl_connected = false;
		}
		else
		{
			m_ctrl_connected = true;
		}
	}
	else if (err != std::errc::operation_would_block)
	{
		m_ctrl_socket.reset();
		m_ctrl_connected = false;
	}

	while (m_ctrl_len)
	{
		u8 type = m_ctrl_buf[0];
		if (type == 'K')
		{
			if (m_ctrl_len < 13)
				break;
			std::memcpy(m_remote_matrix, m_ctrl_buf + 1, 12);
			m_remote_keys = true;
			std::memmove(m_ctrl_buf, m_ctrl_buf + 13, m_ctrl_len - 13);
			m_ctrl_len -= 13;
		}
		else if (type == 'R')
		{
			m_remote_keys = false;
			std::memset(m_remote_matrix, 0, sizeof(m_remote_matrix));
			std::memmove(m_ctrl_buf, m_ctrl_buf + 1, m_ctrl_len - 1);
			m_ctrl_len--;
		}
		else if (type == 'S')
		{
			m_screen_request = true;
			std::memmove(m_ctrl_buf, m_ctrl_buf + 1, m_ctrl_len - 1);
			m_ctrl_len--;
		}
		else if (type == 'T')
		{
			machine().schedule_hard_reset();
			std::memmove(m_ctrl_buf, m_ctrl_buf + 1, m_ctrl_len - 1);
			m_ctrl_len--;
		}
		else if (type == 'W')
		{
			// Wake from the power-off loop, as AC/ON does.
			m_maincpu->set_pc(0x20006d);
			std::memmove(m_ctrl_buf, m_ctrl_buf + 1, m_ctrl_len - 1);
			m_ctrl_len--;
		}
		else if (type == 'M')
		{
			// M + 3-byte address + 2-byte length -> 'M' + bytes.
			if (m_ctrl_len < 6)
				break;
			u32 addr = (u32(m_ctrl_buf[1]) << 16) | (u32(m_ctrl_buf[2]) << 8) | m_ctrl_buf[3];
			u32 len = m_ctrl_buf[4] | (u32(m_ctrl_buf[5]) << 8);
			u8 reply[1 + 0x400];
			reply[0] = 'M';
			if (len > 0x400)
				len = 0x400;
			auto space = &m_maincpu->space(AS_PROGRAM);
			for (u32 i = 0; i < len; i++)
				reply[1 + i] = space->read_byte(addr + i);
			send_ctrl(reply, 1 + len);
			std::memmove(m_ctrl_buf, m_ctrl_buf + 6, m_ctrl_len - 6);
			m_ctrl_len -= 6;
		}
		else if (type == 'Q')
		{
			machine().schedule_exit();
			std::memmove(m_ctrl_buf, m_ctrl_buf + 1, m_ctrl_len - 1);
			m_ctrl_len--;
		}
		else
		{
			std::memmove(m_ctrl_buf, m_ctrl_buf + 1, m_ctrl_len - 1);
			m_ctrl_len--;
		}
	}
}


void cfx9850_state::send_ctrl(void const *data, u32 len)
{
	if (!m_ctrl_socket || !m_ctrl_connected)
		return;
	u32 actual = 0;
	auto err = m_ctrl_socket->write(data, 0, len, actual);
	if (err && err != std::errc::operation_would_block)
	{
		m_ctrl_socket.reset();
		m_ctrl_connected = false;
	}
}


void cfx9850_state::net_poll(s32 param)
{
	open_sockets();
	pump_link();
	pump_ctrl();
}


u16 cfx9850_state::serial_rx_r()
{
	if (m_link_from_host.empty())
		return 0xffff;
	u8 byte = m_link_from_host.front();
	m_link_from_host.pop_front();
	return byte;
}


u8 cfx9850_state::ki_r()
{
	u8 data = 0;

	for (int i = 0; i < 12; i++)
	{
		if (BIT(m_ko, i))
		{
			if (m_remote_keys)
				data |= m_remote_matrix[i];
			else if (m_ki_force)
				data |= m_ki_matrix[i];
			else
				data |= m_ko_port[i]->read();
		}
	}

	return data;
}


u8 cfx9850_state::in0_r()
{
	// The link receiver samples IN0 bit 2.  The calculator's wire is
	// inverted (start = 1, data = ~byte, stop = 0), so present that here.
	u32 pc = m_maincpu->prev_pc();

	if (pc == 0x22277f)
	{
		if (!m_link_rx_active)
		{
			if (!m_link_from_host.empty())
			{
				m_link_rx_byte = m_link_from_host.front();
				m_link_from_host.pop_front();
				m_link_rx_active = true;
				m_link_rx_bit = 0;
				m_link_rx_latch = 1;
				return 0x30 | 0x04;
			}
			m_link_rx_latch = 0;
			return 0x30;
		}
		return 0x30 | 0x04;
	}
	if (pc == 0x22279e)
	{
		if (m_link_rx_active)
		{
			int bit = ((m_link_rx_byte >> m_link_rx_bit) & 1) ^ 1;
			m_link_rx_bit++;
			if (m_link_rx_bit == 8)
				m_link_rx_active = false;
			m_link_rx_latch = bit;
			return 0x30 | (bit ? 0x04 : 0);
		}
		return 0x30 | (m_link_rx_latch ? 0x04 : 0);
	}
	if (pc == 0x2228ec)
	{
		m_link_rx_latch = 0;
		m_link_rx_active = false;
		return 0x30;
	}
	if (pc == 0x270d8b)
	{
		// The service COM Check is a local TX->RX loopback.
		return 0x30 | (m_svc_rx_latch ? 0x04 : 0);
	}
	return 0x30 | (m_link_rx_latch ? 0x04 : 0);
}


static INPUT_PORTS_START(cfx9850)
	PORT_START("KO1")
	/* KI1 */ PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("AC On/Off") PORT_CODE(KEYCODE_BACKSLASH)
			  PORT_BIT(0xfe, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KO2")
	/* KI3 */ PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("EXE Enter") PORT_CODE(KEYCODE_ENTER)
	/* KI4 */ PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("(-) Ans") PORT_CODE(KEYCODE_MINUS)
	/* KI5 */ PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("EXP Pi") PORT_CODE(KEYCODE_EQUALS)
	/* KI6 */ PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME(". SPACE") PORT_CODE(KEYCODE_SPACE)
	/* KI7 */ PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("0   Z") PORT_CODE(KEYCODE_Z)
	PORT_BIT(0x83, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KO3")
	/* KI3 */ PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("- ] Y") PORT_CODE(KEYCODE_Y)
	/* KI4 */ PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("+ [ X") PORT_CODE(KEYCODE_X)
	/* KI5 */ PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("3   W") PORT_CODE(KEYCODE_W)
	/* KI6 */ PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("2   V") PORT_CODE(KEYCODE_V)
	/* KI7 */ PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("1   U") PORT_CODE(KEYCODE_U)
	PORT_BIT(0x83, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KO4")
	/* KI3 */ PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("/ } T") PORT_CODE(KEYCODE_T)
	/* KI4 */ PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("* { S") PORT_CODE(KEYCODE_S)
	/* KI5 */ PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("6   R") PORT_CODE(KEYCODE_R)
	/* KI6 */ PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("5   Q") PORT_CODE(KEYCODE_Q)
	/* KI7 */ PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("4   P") PORT_CODE(KEYCODE_P)
	PORT_BIT(0x83, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KO5")
	/* KI4 */ PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("DEL INS") PORT_CODE(KEYCODE_BACKSPACE)
	/* KI5 */ PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("9   O") PORT_CODE(KEYCODE_O)
	/* KI6 */ PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("8   N") PORT_CODE(KEYCODE_N)
	/* KI7 */ PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("7   M") PORT_CODE(KEYCODE_M)
	PORT_BIT(0x87, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KO6")
	/* KI2 */ PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("-> L") PORT_CODE(KEYCODE_L)
	/* KI3 */ PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME(",   K") PORT_CODE(KEYCODE_K)
	/* KI4 */ PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME(") x^-1 J") PORT_CODE(KEYCODE_J)
	/* KI5 */ PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("( x^(1/3) I") PORT_CODE(KEYCODE_I)
	/* KI6 */ PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F<=>D H") PORT_CODE(KEYCODE_H)
	/* KI7 */ PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("a b/c G") PORT_CODE(KEYCODE_G)
	PORT_BIT(0x81, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KO7")
	/* KI2 */ PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("tan tan^-1 F") PORT_CODE(KEYCODE_F)
	/* KI3 */ PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("cos cos^-1 E") PORT_CODE(KEYCODE_E)
	/* KI4 */ PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("sin sin^-1 D") PORT_CODE(KEYCODE_D)
	/* KI5 */ PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("ln e^x C") PORT_CODE(KEYCODE_C)
	/* KI6 */ PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("log 10^x B") PORT_CODE(KEYCODE_B)
	/* KI7 */ PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("x,theta,t A") PORT_CODE(KEYCODE_A)
	PORT_BIT(0x81, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KO8")
	/* KI2 */ PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Right") PORT_CODE(KEYCODE_RIGHT)
	/* KI3 */ PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Down") PORT_CODE(KEYCODE_DOWN)
	/* KI4 */ PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("EXIT QUIT") PORT_CODE(KEYCODE_STOP)
	/* KI5 */ PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("^ root theta") PORT_CODE(KEYCODE_COMMA)
	/* KI6 */ PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("x^2 sqrt ro") PORT_CODE(KEYCODE_SLASH)
	/* KI7 */ PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("ALPHA ALPHA-LOCK") PORT_CODE(KEYCODE_CAPSLOCK)
	PORT_BIT(0x81, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KO9")
	/* KI2 */ PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Up") PORT_CODE(KEYCODE_UP)
	/* KI3 */ PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Left") PORT_CODE(KEYCODE_LEFT)
	/* KI4 */ PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("MENU SET UP") PORT_CODE(KEYCODE_OPENBRACE)
	/* KI5 */ PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("VARS PRGM") PORT_CODE(KEYCODE_CLOSEBRACE)
	/* KI6 */ PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("OPTN") PORT_CODE(KEYCODE_LCONTROL)
	/* KI7 */ PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("SHIFT") PORT_CODE(KEYCODE_LSHIFT)
	PORT_BIT(0x81, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KO10")
	/* KI2 */ PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F6 G<=>T") PORT_CODE(KEYCODE_F6)
	/* KI3 */ PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F5 G-Solv") PORT_CODE(KEYCODE_F5)
	/* KI4 */ PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F4 Sketch") PORT_CODE(KEYCODE_F4)
	/* KI5 */ PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F3 V-Window") PORT_CODE(KEYCODE_F3)
	/* KI6 */ PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F2 Zoom") PORT_CODE(KEYCODE_F2)
	/* KI7 */ PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F1 Trace") PORT_CODE(KEYCODE_F1)
	PORT_BIT(0x81, IP_ACTIVE_HIGH, IPT_UNUSED)

	// KO11 is not connected
	PORT_START("KO11")
	PORT_BIT(0xff, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KO12")
	/* KI4 */ PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("TEST") PORT_CODE(KEYCODE_TILDE)
	PORT_BIT(0xf7, IP_ACTIVE_HIGH, IPT_UNUSED)
INPUT_PORTS_END


void cfx9850_state::cfx9850_palette(palette_device &palette) const
{
	// Referenced from screenshots in "fx-9750G PLUS User's Guide"
	palette.set_pen_color(0, 0xbb, 0xdd, 0xaa);
	palette.set_pen_color(1, 0x22, 0x55, 0xaa);
	palette.set_pen_color(2, 0x22, 0xaa, 0x55);
	palette.set_pen_color(3, 0xff, 0x55, 0x22);
}


u32 cfx9850_state::screen_update(screen_device &screen, bitmap_ind16 &bitmap, const rectangle &cliprect)
{
	if (m_screen_request && m_ctrl_connected && m_ctrl_socket)
	{
		u8 pkt[1 + 0x800];
		pkt[0] = 'S';
		for (int i = 0; i < 0x800; i++)
			pkt[1 + i] = m_display_ram[i];
		send_ctrl(pkt, sizeof(pkt));
		m_screen_request = false;
	}

	u16 offset = 0;

	for (int i = 0; i < 16; i++)
	{
		int x = 120 - i * 8;

		for (int j = 0; j < 64; j++)
		{
			u8 data1 = m_display_ram[offset];
			u8 data2 = m_display_ram[offset + 0x400];

			for (int b = 0; b < 8; b++)
			{
				bitmap.pix(63-j, x+b) = ( data1 & 0x80 ) ? ( data2 & 0x80 ? 3 : 2 ) : ( data2 & 0x80 ? 1 : 0 );
				data1 <<= 1;
				data2 <<= 1;
			}

			offset++;
		}
	}

	return 0;
}


void cfx9850_state::cfx9850(machine_config &config)
{
	HCD62121(config, m_maincpu, 4300000); /* X1 - 4.3 MHz */
	m_maincpu->set_addrmap(AS_PROGRAM, &cfx9850_state::cfx9850_mem);
	m_maincpu->kol_cb().set(FUNC(cfx9850_state::kol_w));
	m_maincpu->koh_cb().set(FUNC(cfx9850_state::koh_w));
	m_maincpu->port_w_cb().set(FUNC(cfx9850_state::port_w));
	m_maincpu->opt_cb().set(FUNC(cfx9850_state::opt_w));
	m_maincpu->ki_cb().set(FUNC(cfx9850_state::ki_r));
	m_maincpu->port_r_cb().set(FUNC(cfx9850_state::port_r));
	m_maincpu->in0_cb().set(FUNC(cfx9850_state::in0_r));
	m_maincpu->serial_rx_cb().set(FUNC(cfx9850_state::serial_rx_r));

	screen_device &screen(SCREEN(config, "screen", SCREEN_TYPE_LCD));
	screen.set_refresh_hz(60);
	screen.set_size(128, 64);
	screen.set_visarea(0, 127, 0, 63);
	screen.set_screen_update(FUNC(cfx9850_state::screen_update));
	screen.set_palette("palette");

	// TODO: Verify amount of colors and palette. Colors can be changed by changing the contrast.
	PALETTE(config, "palette", FUNC(cfx9850_state::cfx9850_palette), 4);
}


class cfx9850gb_state : public cfx9850_state
{
public:
	cfx9850gb_state(const machine_config &mconfig, device_type type, const char *tag)
		: cfx9850_state(mconfig, type, tag)
	{ }

	void cfx9850gb(machine_config &config);
	void cfx9850gb_mem(address_map &map) ATTR_COLD;
};

void cfx9850gb_state::cfx9850gb_mem(address_map &map)
{
	map(0x000000, 0x007fff).mirror(0x008000).rom();
	map(0x080000, 0x0807ff).ram().share("video_ram");
//  map(0x100000, 0x10ffff) // some memory mapped i/o???
//  map(0x110000, 0x11ffff) // some memory mapped i/o???
	map(0x200000, 0x2fffff).rom().region("bios", 0);
	map(0x400000, 0x40f7ff).ram();
	map(0x40f800, 0x40ffff).ram().share("display_ram");
	map(0x410000, 0x41ffff).ram();
	// the CPU-ROM factory test 00:0754 jumps to 60:0000; the display RAM is
	// mirrored there on the base map and on hardware
	map(0x600000, 0x6007ff).mirror(0xf800).ram().share("display_ram");
	// debugger hook: forced keyboard matrix for headless tests
	map(0xe10000, 0xe1000b).w(FUNC(cfx9850_state::ki_force_w));
//  map(0xe10000, 0xe1ffff) // some memory mapped i/o???
}

void cfx9850gb_state::cfx9850gb(machine_config &config)
{
	cfx9850(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &cfx9850gb_state::cfx9850gb_mem);
}


#define ROM_MAINCPU \
	ROM_REGION(0x8000, "maincpu", 0) \
	ROM_LOAD("hcd62121.bin", 0x0000, 0x8000, CRC(e72075f8) SHA1(f50d176e1c225dab69abfc67702c9dfb296b6a78))

ROM_START(cfx9850)
	ROM_MAINCPU

	ROM_REGION(0x80000, "bios", 0)
	// Unknown yet which rom is which version.
	ROM_SYSTEM_BIOS(0, "rom1", "rom1, version unknown")
	ROMX_LOAD("cfx9850.bin", 0x00000, 0x80000, CRC(6c9bd903) SHA1(d5b6677ab4e0d3f84e5769e89e8f3d101f98f848), ROM_BIOS(0))
	ROM_SYSTEM_BIOS(1, "rom2", "rom2, version unknown")
	ROMX_LOAD("cfx9850b.bin", 0x00000, 0x80000, CRC(cd3c497f) SHA1(1d1aa38205eec7aba3ed6bef7389767e38afe075), ROM_BIOS(1))
ROM_END

ROM_START(cfx9850gb)
	ROM_MAINCPU

	ROM_REGION(0x100000, "bios", 0)
	// White model
	// Back case revision: G359-21
	// PCB revision: PWB-GY355-E4 RJA509401-1 / PWB-GY357-1 RJA509402-1
	ROM_LOAD("r27v802d-34.lsi2", 0x00000, 0x100000, CRC(7ad44c51) SHA1(7cde6074758b5ae474b4eb3ee7396dbfb481ddcf))
ROM_END

} // anonymous namespace


COMP(1996, cfx9850,   0,       0, cfx9850,   cfx9850, cfx9850_state,   empty_init, "Casio", "CFX-9850G",       MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
COMP(1996, cfx9850gb, cfx9850, 0, cfx9850gb, cfx9850, cfx9850gb_state, empty_init, "Casio", "CFX-9850GB Plus", MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
