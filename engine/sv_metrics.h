//========= Copyright Valve Corporation, All rights reserved. ============//
//
// Purpose: Minimal Prometheus-format HTTP metrics endpoint (GET /metrics).
//          Built on CSocketCreator, polled once per frame from NET_RunFrame.
//          Disabled by default; see sv_metrics_* convars.
//
//===========================================================================//

#ifndef SV_METRICS_H
#define SV_METRICS_H

#ifdef _WIN32
#pragma once
#endif

#include "socketcreator.h"
#include "tier1/utlbuffer.h"

class CMetricsServer : public ISocketCreatorListener
{
public:
	CMetricsServer();
	~CMetricsServer();

	// Call once per frame (from NET_RunFrame)
	void RunFrame();

	// Close the listen socket and all connections
	void Shutdown();

	// Called by convar change callbacks: re-create listen socket next frame
	void RequestRebind() { m_bRebind = true; m_bWarnedBind = false; }

	// ISocketCreatorListener
	virtual bool ShouldAcceptSocket( SocketHandle_t hSocket, const netadr_t &netAdr );
	virtual void OnSocketAccepted( SocketHandle_t hSocket, const netadr_t &netAdr, void **ppData );
	virtual void OnSocketClosed( SocketHandle_t hSocket, const netadr_t &netAdr, void *pData );

private:
	enum
	{
		MAX_CONNECTIONS = 8,
		MAX_REQUEST_BYTES = 4096,
	};

	struct Connection_t
	{
		double		m_flAcceptTime;
		int			m_nRecvLen;
		char		m_RecvBuf[ MAX_REQUEST_BYTES + 1 ];
		bool		m_bResponding;
		CUtlBuffer	m_SendBuf;
	};

	bool EnsureListening();
	bool ResolveListenAddress( netadr_t &adr ) const;
	bool IsAddressAllowed( const netadr_t &adr ) const;
	bool CheckToken( const char *pHeaders ) const;
	void HandleRequest( Connection_t *pConn, const netadr_t &adr );
	void QueueResponse( Connection_t *pConn, int nStatus, const char *pReason, const char *pContentType, const void *pBody, int nBodyLen );
	// returns true when the connection should be closed
	bool FlushSend( SocketHandle_t hSocket, Connection_t *pConn );
	void RebuildBodyIfStale();

	CSocketCreator	m_Socket;
	CUtlBuffer		m_Body;
	double			m_flBodyTime;
	double			m_flNextBindAttempt;
	double			m_flBindRetryDelay;
	bool			m_bRebind;
	bool			m_bWarnedBind;
};

CMetricsServer &MetricsServer();

#endif // SV_METRICS_H
