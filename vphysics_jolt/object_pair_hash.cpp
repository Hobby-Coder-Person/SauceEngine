//=============================================================================
// vphysics_jolt - CJoltObjectPairHash (IPhysicsObjectPairHash).
//
// Port of CObjectPairHash (vphysics/physics_environment.cpp). Semantics kept:
//   * pairs are unordered: (a,b) == (b,a)
//   * AddObjectPair of an existing pair is a no-op
//   * each object keeps its partners in insertion order (IVP used a
//     CUtlMultiList with AddToTail); GetPairListForObject returns that order
//   * IsObjectInHash is true only while the object has at least one pair
//     (IVP destroyed an object's list when it became empty)
// The game uses this from the main thread only (no locking, as IVP).
//=============================================================================

#include "jolt_internal.h"

CJoltObjectPairHash::CJoltObjectPairHash()
{
}

CJoltObjectPairHash::~CJoltObjectPairHash()
{
}

//-----------------------------------------------------------------------------
// Helpers
//-----------------------------------------------------------------------------
namespace
{
	// Remove one occurrence of pRemove from pObject's partner list, keeping order.
	// Erases the object's entry when its list becomes empty.
	template < typename MapType >
	void RemoveFromPartnerList( MapType &map, void *pObject, void *pRemove )
	{
		auto it = map.find( pObject );
		if ( it == map.end() )
			return;

		std::vector<void *> &list = it->second;
		auto found = std::find( list.begin(), list.end(), pRemove );
		if ( found != list.end() )
			list.erase( found );

		if ( list.empty() )
			map.erase( it );
	}
}

//-----------------------------------------------------------------------------
// IPhysicsObjectPairHash
//-----------------------------------------------------------------------------
void CJoltObjectPairHash::AddObjectPair( void *pObject0, void *pObject1 )
{
	if ( !m_pairs.insert( MakeKey( pObject0, pObject1 ) ).second )
		return;	// already present

	m_objectToPartners[pObject0].push_back( pObject1 );
	// A self pair is recorded once (IVP listed it twice, which made
	// RemoveAllPairsForObject/GetPairCount report it twice).
	if ( pObject1 != pObject0 )
		m_objectToPartners[pObject1].push_back( pObject0 );
}

void CJoltObjectPairHash::RemoveObjectPair( void *pObject0, void *pObject1 )
{
	if ( m_pairs.erase( MakeKey( pObject0, pObject1 ) ) == 0 )
		return;	// not present

	RemoveFromPartnerList( m_objectToPartners, pObject0, pObject1 );
	if ( pObject1 != pObject0 )
		RemoveFromPartnerList( m_objectToPartners, pObject1, pObject0 );
}

bool CJoltObjectPairHash::IsObjectPairInHash( void *pObject0, void *pObject1 )
{
	return m_pairs.find( MakeKey( pObject0, pObject1 ) ) != m_pairs.end();
}

void CJoltObjectPairHash::RemoveAllPairsForObject( void *pObject0 )
{
	auto it = m_objectToPartners.find( pObject0 );
	if ( it == m_objectToPartners.end() )
		return;

	// Take the list out first: removing the reverse entries may touch the map.
	std::vector<void *> partners;
	partners.swap( it->second );
	m_objectToPartners.erase( it );

	for ( void *pOther : partners )
	{
		m_pairs.erase( MakeKey( pObject0, pOther ) );
		if ( pOther != pObject0 )
			RemoveFromPartnerList( m_objectToPartners, pOther, pObject0 );
	}
}

bool CJoltObjectPairHash::IsObjectInHash( void *pObject0 )
{
	return m_objectToPartners.find( pObject0 ) != m_objectToPartners.end();
}

int CJoltObjectPairHash::GetPairCountForObject( void *pObject0 )
{
	auto it = m_objectToPartners.find( pObject0 );
	if ( it == m_objectToPartners.end() )
		return 0;
	return (int)it->second.size();
}

int CJoltObjectPairHash::GetPairListForObject( void *pObject0, int nMaxCount, void **ppObjectList )
{
	if ( nMaxCount <= 0 || !ppObjectList )
		return 0;

	auto it = m_objectToPartners.find( pObject0 );
	if ( it == m_objectToPartners.end() )
		return 0;

	const std::vector<void *> &list = it->second;
	const int nCount = Min( nMaxCount, (int)list.size() );
	for ( int i = 0; i < nCount; ++i )
		ppObjectList[i] = list[i];
	return nCount;
}

//-----------------------------------------------------------------------------
// Factory
//-----------------------------------------------------------------------------
IPhysicsObjectPairHash *CreateJoltObjectPairHash()
{
	return new CJoltObjectPairHash;
}
