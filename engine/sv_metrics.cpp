//========= Copyright Valve Corporation, All rights reserved. ============//
//
// Purpose: Minimal Prometheus-format HTTP metrics endpoint.
//
//   GET /metrics  ->  HTTP/1.0 200, Content-Type: text/plain; version=0.0.4
//
//   Polled once per frame from NET_RunFrame(); every socket is non-blocking,
//   nothing here can stall the server frame. Off by default (sv_metrics_enable 0),
//   bound to 127.0.0.1 by default, IPv4 allow-list + optional bearer token.
//
//===========================================================================//

#if defined(_WIN32)
#if !defined(_X360)
#include <winsock.h>
#endif
#undef SetPort // winsock screws with the SetPort string... *sigh*
#define MSG_NOSIGNAL 0
#elif POSIX
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <errno.h>
#define WSAGetLastError() errno
#ifdef OSX
#define MSG_NOSIGNAL 0
#endif
#endif

#include <stdarg.h>
#include <tier0/dbg.h>
#include "tier0/platform.h"
#include "tier0/memalloc.h"
#include "tier1/strtools.h"
#include "tier1/convar.h"
#include "server.h"
#include "host.h"
#include "sys_dll.h"
#include "net.h"
#include "sv_metrics.h"

#if defined( _X360 )
#include "xbox/xbox_win32stubs.h"
#endif

// memdbgon must be the last include file in a .cpp file!!!
#include "tier0/memdbgon.h"

// Non-fatal "try again later" socket condition (EINTR counts as would-block on POSIX)
static bool MetricsSocketRetry()
{
#ifdef POSIX
	if ( errno == EINTR )
		return true;
#endif
	return SocketWouldBlock();
}

#define METRICS_IDLE_TIMEOUT		2.0		// seconds a connection may live in total
#define METRICS_BODY_MAX_AGE		0.25	// seconds a cached body stays valid
#define METRICS_BIND_RETRY_MIN		5.0		// first retry delay after a bind failure
#define METRICS_BIND_RETRY_MAX		300.0	// retry delay cap (doubles each failure)

static CMetricsServer g_MetricsServer;
CMetricsServer &MetricsServer()
{
	return g_MetricsServer;
}

static void MetricsAddrChanged_f( IConVar *pConVar, const char *pOldString, float flOldValue )
{
	MetricsServer().RequestRebind();
}

ConVar sv_metrics_enable( "sv_metrics_enable", "0", FCVAR_DONTRECORD, "Enable the Prometheus HTTP metrics endpoint (GET /metrics).", true, 0, true, 1, MetricsAddrChanged_f );
ConVar sv_metrics_port( "sv_metrics_port", "27020", FCVAR_DONTRECORD, "TCP port of the HTTP metrics endpoint.", true, 1, true, 65535, MetricsAddrChanged_f );
ConVar sv_metrics_ip( "sv_metrics_ip", "127.0.0.1", FCVAR_DONTRECORD, "IPv4 address the metrics endpoint binds to. Empty = use the 'ip' convar ('localhost' there means all interfaces).", MetricsAddrChanged_f );
ConVar sv_metrics_allow( "sv_metrics_allow", "127.0.0.1", FCVAR_DONTRECORD, "Comma-separated IPv4 addresses/CIDRs allowed to scrape /metrics (e.g. '127.0.0.1,10.0.0.0/8'). Empty = loopback only." );
ConVar sv_metrics_token( "sv_metrics_token", "", FCVAR_DONTRECORD | FCVAR_SERVER_CANNOT_QUERY | FCVAR_PROTECTED, "If set, /metrics requires the header 'Authorization: Bearer <token>'." );

//-----------------------------------------------------------------------------
// Helpers
//-----------------------------------------------------------------------------
static void AppendF( CUtlBuffer &buf, const char *pFmt, ... )
{
	char temp[1024];
	va_list args;
	va_start( args, pFmt );
	int nLen = V_vsnprintf( temp, sizeof( temp ), pFmt, args );
	va_end( args );
	if ( nLen < 0 )
		return;
	if ( nLen >= (int)sizeof( temp ) )
		nLen = sizeof( temp ) - 1;
	buf.Put( temp, nLen );
}

// Prometheus label value escaping: backslash, double-quote and line feed.
static void AppendLabelValue( CUtlBuffer &buf, const char *pValue )
{
	if ( !pValue )
		return;
	for ( const char *p = pValue; *p; ++p )
	{
		switch ( *p )
		{
		case '\\': buf.Put( "\\\\", sizeof( "\\\\" ) - 1 ); break;
		case '"':  buf.Put( "\\\"", sizeof( "\\\"" ) - 1 ); break;
		case '\n': buf.Put( "\\n", sizeof( "\\n" ) - 1 ); break;
		case '\r': break;
		default:   buf.PutChar( *p ); break;
		}
	}
}

static void AppendGauge( CUtlBuffer &buf, const char *pName, const char *pType, const char *pHelp, double flValue )
{
	AppendF( buf, "# HELP %s %s\n# TYPE %s %s\n", pName, pHelp, pName, pType );
	// %.17g is lossless for doubles, %.6f keeps integers readable; pick by magnitude
	if ( flValue == (double)(int64)flValue && flValue > -1e15 && flValue < 1e15 )
		AppendF( buf, "%s %lld\n", pName, (long long)flValue );
	else
		AppendF( buf, "%s %.9g\n", pName, flValue );
}

static uint64 GetProcessMemoryBytes()
{
#if defined( _WIN32 ) && !defined( _X360 )
	// Resolve at runtime so no psapi.lib link dependency is needed.
	struct MetricsProcMemCounters_t
	{
		DWORD	cb;
		DWORD	PageFaultCount;
		SIZE_T	PeakWorkingSetSize;
		SIZE_T	WorkingSetSize;
		SIZE_T	QuotaPeakPagedPoolUsage;
		SIZE_T	QuotaPagedPoolUsage;
		SIZE_T	QuotaPeakNonPagedPoolUsage;
		SIZE_T	QuotaNonPagedPoolUsage;
		SIZE_T	PagefileUsage;
		SIZE_T	PeakPagefileUsage;
	};
	typedef BOOL (WINAPI *PFN_GetProcessMemoryInfo)( HANDLE, MetricsProcMemCounters_t *, DWORD );
	static PFN_GetProcessMemoryInfo s_pfn = NULL;
	static bool s_bResolved = false;
	if ( !s_bResolved )
	{
		s_bResolved = true;
		HMODULE hKernel = GetModuleHandleA( "kernel32.dll" );
		if ( hKernel )
			s_pfn = (PFN_GetProcessMemoryInfo)GetProcAddress( hKernel, "K32GetProcessMemoryInfo" );
		if ( !s_pfn )
		{
			HMODULE hPsapi = LoadLibraryA( "psapi.dll" );
			if ( hPsapi )
				s_pfn = (PFN_GetProcessMemoryInfo)GetProcAddress( hPsapi, "GetProcessMemoryInfo" );
		}
	}
	if ( s_pfn )
	{
		MetricsProcMemCounters_t pmc;
		memset( &pmc, 0, sizeof( pmc ) );
		pmc.cb = sizeof( pmc );
		if ( s_pfn( GetCurrentProcess(), &pmc, sizeof( pmc ) ) )
			return (uint64)pmc.WorkingSetSize;
	}
	return 0;
#else
	return (uint64)ApproximateProcessMemoryUsage();
#endif
}

// Parses "a.b.c.d" or "a.b.c.d/n" into host-order address + mask.
// Strict: digits only (no sign/spaces), nothing may follow the token.
static bool ParseCIDR( const char *pTok, uint32 &nAddr, uint32 &nMask )
{
	if ( !pTok || pTok[0] < '0' || pTok[0] > '9' )
		return false;
	for ( const char *p = pTok; *p; ++p )
	{
		if ( !( ( *p >= '0' && *p <= '9' ) || *p == '.' || *p == '/' ) )
			return false;
	}

	int a, b, c, d, bits = 32, nUsed = 0;
	if ( sscanf( pTok, "%3d.%3d.%3d.%3d%n", &a, &b, &c, &d, &nUsed ) != 4 || nUsed <= 0 )
		return false;
	const char *pRest = pTok + nUsed;
	if ( *pRest == '/' )
	{
		++pRest;
		if ( *pRest < '0' || *pRest > '9' )
			return false;
		int nUsed2 = 0;
		if ( sscanf( pRest, "%2d%n", &bits, &nUsed2 ) != 1 || nUsed2 <= 0 )
			return false;
		pRest += nUsed2;
	}
	if ( *pRest != 0 )
		return false;
	if ( a < 0 || a > 255 || b < 0 || b > 255 || c < 0 || c > 255 || d < 0 || d > 255 || bits < 0 || bits > 32 )
		return false;
	nAddr = ( (uint32)a << 24 ) | ( (uint32)b << 16 ) | ( (uint32)c << 8 ) | (uint32)d;
	nMask = ( bits == 0 ) ? 0u : ( 0xFFFFFFFFu << ( 32 - bits ) );
	return true;
}

//-----------------------------------------------------------------------------
// CMetricsServer
//-----------------------------------------------------------------------------
#ifdef _MSC_VER
#pragma warning ( disable : 4355 ) // 'this' used in base member initializer list
#endif
CMetricsServer::CMetricsServer() : m_Socket( this )
{
	m_flBodyTime = -1.0;
	m_flNextBindAttempt = 0.0;
	m_flBindRetryDelay = METRICS_BIND_RETRY_MIN;
	m_bRebind = true;
	m_bWarnedBind = false;
}
#ifdef _MSC_VER
#pragma warning ( default : 4355 )
#endif

CMetricsServer::~CMetricsServer()
{
	Shutdown();
}

void CMetricsServer::Shutdown()
{
	m_Socket.Disconnect();
}

bool CMetricsServer::ResolveListenAddress( netadr_t &adr ) const
{
	const char *pIP = sv_metrics_ip.GetString();
	if ( !pIP || !pIP[0] )
	{
		static ConVarRef ipname( "ip" );
		pIP = ipname.IsValid() ? ipname.GetString() : "";
		if ( !pIP || !pIP[0] || !V_stricmp( pIP, "localhost" ) )
			pIP = "0.0.0.0";
	}

	uint32 nAddr, nMask;
	if ( !ParseCIDR( pIP, nAddr, nMask ) || nMask != 0xFFFFFFFFu )
		return false;

	adr.SetType( NA_IP );
	adr.SetIP( nAddr );
	adr.SetPort( (unsigned short)sv_metrics_port.GetInt() );
	return true;
}

bool CMetricsServer::EnsureListening()
{
	if ( m_bRebind )
	{
		m_Socket.Disconnect();
		m_bRebind = false;
		m_flNextBindAttempt = 0.0;
		m_flBindRetryDelay = METRICS_BIND_RETRY_MIN;
	}

	if ( m_Socket.IsListening() )
		return true;

	double flNow = Plat_FloatTime();
	if ( flNow < m_flNextBindAttempt )
		return false;
	m_flNextBindAttempt = flNow + m_flBindRetryDelay;
	m_flBindRetryDelay = ( m_flBindRetryDelay * 2.0 < METRICS_BIND_RETRY_MAX ) ? m_flBindRetryDelay * 2.0 : METRICS_BIND_RETRY_MAX;

	netadr_t adr;
	if ( !ResolveListenAddress( adr ) )
	{
		if ( !m_bWarnedBind )
		{
			Warning( "sv_metrics: invalid bind address '%s' (need an IPv4 address)\n", sv_metrics_ip.GetString() );
			m_bWarnedBind = true;
		}
		return false;
	}

	if ( !m_Socket.CreateListenSocket( adr ) )
	{
		if ( !m_bWarnedBind )
		{
			Warning( "sv_metrics: failed to listen on %s, will retry with backoff (up to %.0f s)\n", adr.ToString(), METRICS_BIND_RETRY_MAX );
			m_bWarnedBind = true;
		}
		return false;
	}

	m_bWarnedBind = false;
	m_flBindRetryDelay = METRICS_BIND_RETRY_MIN;
	DevMsg( "sv_metrics: serving http://%s/metrics\n", adr.ToString() );
	return true;
}

bool CMetricsServer::ShouldAcceptSocket( SocketHandle_t hSocket, const netadr_t &netAdr )
{
	// Drop non-allowed peers before they can occupy a slot (403 in HandleRequest stays as fallback)
	if ( !IsAddressAllowed( netAdr ) )
		return false;
	// slowloris guard: cap concurrent connections
	return m_Socket.GetAcceptedSocketCount() < MAX_CONNECTIONS;
}

void CMetricsServer::OnSocketAccepted( SocketHandle_t hSocket, const netadr_t &netAdr, void **ppData )
{
#if defined( OSX ) || defined( __APPLE__ )
	// MSG_NOSIGNAL does not exist on macOS; suppress SIGPIPE per socket instead
	int nNoSigPipe = 1;
	setsockopt( hSocket, SOL_SOCKET, SO_NOSIGPIPE, (const char *)&nNoSigPipe, sizeof( nNoSigPipe ) );
#endif
	Connection_t *pConn = new Connection_t;
	pConn->m_flAcceptTime = Plat_FloatTime();
	pConn->m_nRecvLen = 0;
	pConn->m_RecvBuf[0] = 0;
	pConn->m_bResponding = false;
	*ppData = pConn;
}

void CMetricsServer::OnSocketClosed( SocketHandle_t hSocket, const netadr_t &netAdr, void *pData )
{
	delete (Connection_t *)pData;
}

bool CMetricsServer::IsAddressAllowed( const netadr_t &adr ) const
{
	uint32 nClient = adr.GetIPHostByteOrder();

	const char *pList = sv_metrics_allow.GetString();
	if ( !pList || !pList[0] )
		return ( nClient >> 24 ) == 127;

	char szList[1024];
	if ( V_strlen( pList ) >= (int)sizeof( szList ) )
	{
		static bool s_bWarned = false;
		if ( !s_bWarned )
		{
			Warning( "sv_metrics: sv_metrics_allow is longer than %d chars, denying all scrapers\n", (int)sizeof( szList ) - 1 );
			s_bWarned = true;
		}
		return false; // fail closed rather than truncating an entry
	}
	V_strncpy( szList, pList, sizeof( szList ) );

	char *pCur = szList;
	while ( pCur && *pCur )
	{
		char *pComma = strchr( pCur, ',' );
		if ( pComma )
			*pComma = 0;

		// trim
		while ( *pCur == ' ' || *pCur == '\t' )
			++pCur;
		char *pEnd = pCur + V_strlen( pCur );
		while ( pEnd > pCur && ( pEnd[-1] == ' ' || pEnd[-1] == '\t' ) )
			*--pEnd = 0;

		if ( !V_strcmp( pCur, "*" ) )
			return true;

		uint32 nAddr, nMask;
		if ( ParseCIDR( pCur, nAddr, nMask ) && ( nClient & nMask ) == ( nAddr & nMask ) )
			return true;

		pCur = pComma ? pComma + 1 : NULL;
	}
	return false;
}

// pHeaders points at the header block (after the request line), NUL terminated
bool CMetricsServer::CheckToken( const char *pHeaders ) const
{
	const char *pToken = sv_metrics_token.GetString();
	if ( !pToken || !pToken[0] )
		return true;

	const char *pLine = pHeaders;
	while ( pLine && *pLine )
	{
		const char *pEol = strchr( pLine, '\n' );
		int nLineLen = pEol ? (int)( pEol - pLine ) : V_strlen( pLine );
		if ( nLineLen > 0 && pLine[nLineLen - 1] == '\r' )
			--nLineLen;

		static const char s_szAuth[] = "authorization:";
		const int nAuthLen = sizeof( s_szAuth ) - 1;
		if ( nLineLen > nAuthLen && !V_strnicmp( pLine, s_szAuth, nAuthLen ) )
		{
			const char *p = pLine + nAuthLen;
			const char *pLineEnd = pLine + nLineLen;
			while ( p < pLineEnd && ( *p == ' ' || *p == '\t' ) )
				++p;
			if ( pLineEnd - p > 7 && !V_strnicmp( p, "bearer ", 7 ) )
			{
				p += 7;
				while ( p < pLineEnd && ( *p == ' ' || *p == '\t' ) )
					++p;
				while ( pLineEnd > p && ( pLineEnd[-1] == ' ' || pLineEnd[-1] == '\t' ) )
					--pLineEnd;

				// constant-time compare
				int nGiven = (int)( pLineEnd - p );
				int nWant = V_strlen( pToken );
				unsigned int diff = (unsigned int)( nGiven ^ nWant );
				for ( int i = 0; i < nWant; ++i )
				{
					char c = ( i < nGiven ) ? p[i] : 0;
					diff |= (unsigned int)( c ^ pToken[i] );
				}
				return diff == 0;
			}
			return false;
		}

		pLine = pEol ? pEol + 1 : NULL;
	}
	return false;
}

void CMetricsServer::QueueResponse( Connection_t *pConn, int nStatus, const char *pReason, const char *pContentType, const void *pBody, int nBodyLen )
{
	pConn->m_SendBuf.Purge();
	AppendF( pConn->m_SendBuf,
		"HTTP/1.0 %d %s\r\n"
		"Content-Type: %s\r\n"
		"Content-Length: %d\r\n"
		"Cache-Control: no-store\r\n"
		"Connection: close\r\n"
		"%s"
		"\r\n",
		nStatus, pReason, pContentType, nBodyLen,
		nStatus == 401 ? "WWW-Authenticate: Bearer\r\n" : ( nStatus == 405 ? "Allow: GET\r\n" : "" ) );
	if ( pBody && nBodyLen > 0 )
		pConn->m_SendBuf.Put( pBody, nBodyLen );
	pConn->m_bResponding = true;
}

void CMetricsServer::HandleRequest( Connection_t *pConn, const netadr_t &adr )
{
	static const char s_szText[] = "text/plain; charset=utf-8";

	if ( !IsAddressAllowed( adr ) )
	{
		static const char s_szBody[] = "forbidden\n";
		QueueResponse( pConn, 403, "Forbidden", s_szText, s_szBody, sizeof( s_szBody ) - 1 );
		return;
	}

	// Request line: METHOD SP TARGET SP VERSION
	char *pReq = pConn->m_RecvBuf;
	char *pEol = strchr( pReq, '\n' );
	const char *pHeaders = pEol ? pEol + 1 : "";
	if ( pEol )
		*pEol = 0;

	char szMethod[16] = { 0 };
	char szTarget[256] = { 0 };
	if ( sscanf( pReq, "%15s %255s", szMethod, szTarget ) != 2 )
	{
		static const char s_szBody[] = "bad request\n";
		QueueResponse( pConn, 400, "Bad Request", s_szText, s_szBody, sizeof( s_szBody ) - 1 );
		return;
	}

	if ( !CheckToken( pHeaders ) )
	{
		static const char s_szBody[] = "unauthorized\n";
		QueueResponse( pConn, 401, "Unauthorized", s_szText, s_szBody, sizeof( s_szBody ) - 1 );
		return;
	}

	// strip query string
	char *pQuery = strchr( szTarget, '?' );
	if ( pQuery )
		*pQuery = 0;

	if ( V_strcmp( szTarget, "/metrics" ) )
	{
		static const char s_szBody[] = "not found, try /metrics\n";
		QueueResponse( pConn, 404, "Not Found", s_szText, s_szBody, sizeof( s_szBody ) - 1 );
		return;
	}

	if ( V_strcmp( szMethod, "GET" ) )
	{
		static const char s_szBody[] = "method not allowed\n";
		QueueResponse( pConn, 405, "Method Not Allowed", s_szText, s_szBody, sizeof( s_szBody ) - 1 );
		return;
	}

	RebuildBodyIfStale();
	QueueResponse( pConn, 200, "OK", "text/plain; version=0.0.4; charset=utf-8", m_Body.Base(), m_Body.TellPut() );
}

bool CMetricsServer::FlushSend( SocketHandle_t hSocket, Connection_t *pConn )
{
	CUtlBuffer &buf = pConn->m_SendBuf;
	while ( buf.GetBytesRemaining() > 0 )
	{
		int nSent = send( hSocket, (const char *)buf.PeekGet(), buf.GetBytesRemaining(), MSG_NOSIGNAL );
		if ( nSent > 0 )
		{
			buf.SeekGet( CUtlBuffer::SEEK_CURRENT, nSent );
			continue;
		}
		if ( nSent < 0 && MetricsSocketRetry() )
			return false; // try again next frame
		return true; // error / peer gone
	}
	return true; // all sent
}

void CMetricsServer::RebuildBodyIfStale()
{
	double flNow = Plat_FloatTime();
	if ( m_flBodyTime >= 0.0 && ( flNow - m_flBodyTime ) < METRICS_BODY_MAX_AGE && m_Body.TellPut() > 0 )
		return;
	m_flBodyTime = flNow;

	CUtlBuffer &b = m_Body;
	b.Purge();

	const bool bActive = sv.IsActive();

	float flIn = 0.0f, flOut = 0.0f;
	if ( bActive )
		sv.GetNetStats( flIn, flOut );

	double flFrameTime = host_frametime;
	double flFPS = ( flFrameTime > 0.0 ) ? ( 1.0 / flFrameTime ) : 0.0;

	int nPlayers = 0, nBots = 0, nMaxPlayers = 0, nConnections = 0, nEdicts = 0;
	if ( bActive )
	{
		nPlayers = sv.GetNumClients() - sv.GetNumProxies();
		nBots = sv.GetNumFakeClients();
		nMaxPlayers = sv.GetMaxClients();
		nConnections = sv.GetNumConnections();
		nEdicts = sv.num_edicts - sv.free_edicts;
	}

	AppendGauge( b, "srcds_up", "gauge", "1 if the server process is responding.", 1 );
	AppendGauge( b, "srcds_server_active", "gauge", "1 if a map is loaded and the server is active.", bActive ? 1 : 0 );
	AppendGauge( b, "srcds_fps", "gauge", "Server frames per second (1/host_frametime).", flFPS );
	AppendGauge( b, "srcds_frametime_seconds", "gauge", "Duration of the last host frame in seconds.", flFrameTime );
	AppendGauge( b, "srcds_cpu_usage", "gauge", "Server CPU usage as a fraction (0-1), as reported by 'stats'.", bActive ? sv.GetCPUUsage() : 0.0 );
	AppendGauge( b, "srcds_players", "gauge", "Connected players excluding SourceTV proxies (bots included).", nPlayers );
	AppendGauge( b, "srcds_bots", "gauge", "Connected fake clients (bots).", nBots );
	AppendGauge( b, "srcds_max_players", "gauge", "Maximum number of player slots.", nMaxPlayers );
	AppendGauge( b, "srcds_connections", "gauge", "Client connections accepted since the current map started (resets to 0 on map change).", nConnections );
	AppendGauge( b, "srcds_edicts_used", "gauge", "Edicts in use.", nEdicts );
	AppendGauge( b, "srcds_net_in_bytes_per_second", "gauge", "Average incoming network traffic in bytes per second.", flIn );
	AppendGauge( b, "srcds_net_out_bytes_per_second", "gauge", "Average outgoing network traffic in bytes per second.", flOut );
	AppendGauge( b, "srcds_memory_bytes", "gauge", "Process memory usage in bytes (resident/working set; 0 if unavailable).", (double)GetProcessMemoryBytes() );
	AppendGauge( b, "srcds_uptime_seconds", "counter", "Seconds since the engine started.", (double)(int64)Plat_FloatTime() );
	AppendGauge( b, "srcds_map_changes_total", "counter", "Number of map spawns since the engine started.", bActive ? (double)sv.GetSpawnCount() : 0.0 );

	static ConVarRef hostname( "hostname" );
	const char *pHostname = hostname.IsValid() ? hostname.GetString() : "";
	const char *pMap = bActive ? sv.GetMapName() : "";
	const char *pVersion = GetSteamInfIDVersionInfo().szVersionString;

	AppendF( b, "# HELP srcds_info Static server information, value is always 1.\n# TYPE srcds_info gauge\n" );
	b.Put( "srcds_info{map=\"", sizeof( "srcds_info{map=\"" ) - 1 );
	AppendLabelValue( b, pMap );
	b.Put( "\",hostname=\"", sizeof( "\",hostname=\"" ) - 1 );
	AppendLabelValue( b, pHostname );
	b.Put( "\",version=\"", sizeof( "\",version=\"" ) - 1 );
	AppendLabelValue( b, pVersion );
	b.Put( "\"} 1\n", sizeof( "\"} 1\n" ) - 1 );
}

void CMetricsServer::RunFrame()
{
	if ( !sv_metrics_enable.GetBool() )
	{
		if ( m_Socket.IsListening() || m_Socket.GetAcceptedSocketCount() > 0 )
			m_Socket.Disconnect();
		m_bRebind = true;
		return;
	}

	if ( !EnsureListening() )
		return;

	m_Socket.RunFrame(); // accepts at most one connection per frame

	const double flNow = Plat_FloatTime();
	int nCount = m_Socket.GetAcceptedSocketCount();
	for ( int i = nCount - 1; i >= 0; --i )
	{
		Connection_t *pConn = (Connection_t *)m_Socket.GetAcceptedSocketData( i );
		SocketHandle_t hSocket = m_Socket.GetAcceptedSocketHandle( i );
		if ( !pConn )
		{
			m_Socket.CloseAcceptedSocket( i );
			continue;
		}

		if ( flNow - pConn->m_flAcceptTime > METRICS_IDLE_TIMEOUT )
		{
			m_Socket.CloseAcceptedSocket( i );
			continue;
		}

		if ( !pConn->m_bResponding )
		{
			int nSpace = MAX_REQUEST_BYTES - pConn->m_nRecvLen;
			int nRecv = recv( hSocket, pConn->m_RecvBuf + pConn->m_nRecvLen, nSpace, 0 );
			if ( nRecv == 0 || ( nRecv < 0 && !MetricsSocketRetry() ) )
			{
				m_Socket.CloseAcceptedSocket( i );
				continue;
			}
			if ( nRecv < 0 )
				continue; // nothing yet

			pConn->m_nRecvLen += nRecv;
			pConn->m_RecvBuf[pConn->m_nRecvLen] = 0;

			bool bComplete = ( strstr( pConn->m_RecvBuf, "\r\n\r\n" ) != NULL ) || ( strstr( pConn->m_RecvBuf, "\n\n" ) != NULL );
			if ( !bComplete )
			{
				if ( pConn->m_nRecvLen >= MAX_REQUEST_BYTES )
				{
					static const char s_szBody[] = "request header too large\n";
					QueueResponse( pConn, 431, "Request Header Fields Too Large", "text/plain; charset=utf-8", s_szBody, sizeof( s_szBody ) - 1 );
				}
				else
				{
					continue;
				}
			}
			else
			{
				HandleRequest( pConn, m_Socket.GetAcceptedSocketAddress( i ) );
			}
		}

		if ( pConn->m_bResponding && FlushSend( hSocket, pConn ) )
		{
			m_Socket.CloseAcceptedSocket( i );
		}
	}
}
