/** ***********************************************************************************************
* @brief		Special indices for safe handling of node, object, marker, ... indices
* @details		Details:
 				- mbs.AddNode(...), mbs.AddObject(...), ...
                - nodes can be of one category: ODE1coordinates, ODE2coordinates, AEvariables, DataVariables
*
* @author		Gerstmayr Johannes
* @date			2018-05-17 (generated)
* @pre			...
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
* 				
*
* *** Example code ***
*
************************************************************************************************ */
#ifndef ITEMINDICES__H
#define ITEMINDICES__H

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h" //defines Real
#include <memory> //std::shared_ptr, std::weak_ptr of the item handles

class MainSystem;

//! the token of the item handles of a system: a handle keeps a weak_ptr to it, which expires when the system is reset
//! or deleted; a copy of a system gets a token of its own (docs/dev/design/itemHandles.md, section 3.1)
class ItemHandleToken
{
	std::shared_ptr<char> token = std::make_shared<char>(0);
public:
	ItemHandleToken() {}
	ItemHandleToken(const ItemHandleToken&) {}
	ItemHandleToken& operator=(const ItemHandleToken&) { return *this; }
	//! a new token: the handles of the old one expire
	void Renew() { token = std::make_shared<char>(0); }
	const std::shared_ptr<char>& Get() const { return token; }
};

//! what makes an index a handle: the system it belongs to and the token of that system; both empty in an index made
//! by the user (exu.ObjectIndex(3)), which is a number only
class ItemHandleBase
{
public:
	MainSystem* mainSystem = nullptr;	//!< the system of the item; valid only while token has not expired
	std::weak_ptr<char> token;			//!< expires when the system is reset or deleted

	void SetMainSystem(MainSystem* system, const std::shared_ptr<char>& systemToken) { mainSystem = system; token = systemToken; }
	//! true if the index knows a system, which still exists and has not been reset
	bool HasValidSystem() const { return mainSystem != nullptr && !token.expired(); }
};


//! class which contains index which can only be used for node numbers (avoids mixing different indices ...)
class NodeIndex : public ItemHandleBase
{
private:
	Index index; //index of item
public:
	NodeIndex() { index = EXUstd::InvalidIndex; }
	NodeIndex(Index indexInit) { index = indexInit; }
	//! operator to convert (explicitly) to Index; how to convert with pybind11?
	explicit operator Index() const
	{
		return index;
	}
	Index GetIndex() const
	{
		return index;
	}
	void SetIndex(Index indexInit)
	{
		index = indexInit;
	}
	STDstring GetTypeString() const
	{
		return STDstring("NodeIndex");
	}

	//! operators for computation with index, e.g., when used in FEM or other modules
	friend Index operator+(Index a, const NodeIndex& b)
	{
		return a + b.index;
	}
	friend Index operator+(const NodeIndex& a, Index b)
	{
		return a.index + b;
	}
	friend Index operator-(Index a, const NodeIndex& b)
	{
		return a - b.index;
	}
	friend Index operator-(const NodeIndex& a, Index b)
	{
		return a.index - b;
	}
	friend Index operator*(Index a, const NodeIndex& b)
	{
		return a*b.index;
	}
	friend Index operator*(const NodeIndex& a, Index b)
	{
		return a.index*b;
	}
	friend Index operator-(const NodeIndex& a)
	{
		return -a.index;
	}

};

//! class which contains index which can only be used for object numbers (avoids mixing different indices ...)
class ObjectIndex : public ItemHandleBase
{
private:
	Index index; //index of item
public:
	ObjectIndex() { index = EXUstd::InvalidIndex; }
	ObjectIndex(Index indexInit) { index = indexInit; }
	//! operator to convert (explicitly) to Index; how to convert with pybind11?
	explicit operator Index() const //'explicit' this does not allow implicit conversion
	//operator Index() const
	{
		return index;
	}
	Index GetIndex() const
	{
		return index;
	}
	void SetIndex(Index indexInit)
	{
		index = indexInit;
	}
	STDstring GetTypeString() const
	{
		return STDstring("ObjectIndex");
	}
	//! operators for computation with index, e.g., when used in FEM or other modules
	friend Index operator+(Index a, const ObjectIndex& b)
	{
		return a + b.index;
	}
	friend Index operator+(const ObjectIndex& a, Index b)
	{
		return a.index + b;
	}
	friend Index operator-(Index a, const ObjectIndex& b)
	{
		return a - b.index;
	}
	friend Index operator-(const ObjectIndex& a, Index b)
	{
		return a.index - b;
	}
	friend Index operator*(Index a, const ObjectIndex& b)
	{
		return a * b.index;
	}
	friend Index operator*(const ObjectIndex& a, Index b)
	{
		return a.index*b;
	}
	friend Index operator-(const ObjectIndex& a)
	{
		return -a.index;
	}
};

//! class which contains index which can only be used for marker numbers (avoids mixing different indices ...)
class MarkerIndex : public ItemHandleBase
{
private:
	Index index; //index of item
public:
	MarkerIndex() { index = EXUstd::InvalidIndex; }
	MarkerIndex(Index indexInit) { index = indexInit; }
	//! operator to convert (explicitly) to Index; how to convert with pybind11?
	explicit operator Index() const
	{
		return index;
	}
	Index GetIndex() const
	{
		return index;
	}
	void SetIndex(Index indexInit)
	{
		index = indexInit;
	}
	STDstring GetTypeString() const
	{
		return STDstring("MarkerIndex");
	}
	//! operators for computation with index, e.g., when used in FEM or other modules
	friend Index operator+(Index a, const MarkerIndex& b)
	{
		return a + b.index;
	}
	friend Index operator+(const MarkerIndex& a, Index b)
	{
		return a.index + b;
	}
	friend Index operator-(Index a, const MarkerIndex& b)
	{
		return a - b.index;
	}
	friend Index operator-(const MarkerIndex& a, Index b)
	{
		return a.index - b;
	}
	friend Index operator*(Index a, const MarkerIndex& b)
	{
		return a * b.index;
	}
	friend Index operator*(const MarkerIndex& a, Index b)
	{
		return a.index*b;
	}
	friend Index operator-(const MarkerIndex& a)
	{
		return -a.index;
	}
};

//! class which contains index which can only be used for load numbers (avoids mixing different indices ...)
class LoadIndex : public ItemHandleBase
{
private:
	Index index; //index of item
public:
	LoadIndex() { index = EXUstd::InvalidIndex; }
	LoadIndex(Index indexInit) { index = indexInit; }
	//! operator to convert (explicitly) to Index; how to convert with pybind11?
	explicit operator Index() const
	{
		return index;
	}
	Index GetIndex() const
	{
		return index;
	}
	void SetIndex(Index indexInit)
	{
		index = indexInit;
	}
	STDstring GetTypeString() const
	{
		return STDstring("LoadIndex");
	}
	//! operators for computation with index, e.g., when used in FEM or other modules
	friend Index operator+(Index a, const LoadIndex& b)
	{
		return a + b.index;
	}
	friend Index operator+(const LoadIndex& a, Index b)
	{
		return a.index + b;
	}
	friend Index operator-(Index a, const LoadIndex& b)
	{
		return a - b.index;
	}
	friend Index operator-(const LoadIndex& a, Index b)
	{
		return a.index - b;
	}
	friend Index operator*(Index a, const LoadIndex& b)
	{
		return a * b.index;
	}
	friend Index operator*(const LoadIndex& a, Index b)
	{
		return a.index*b;
	}
	friend Index operator-(const LoadIndex& a)
	{
		return -a.index;
	}
};

//! class which contains index which can only be used for sensor numbers (avoids mixing different indices ...)
class SensorIndex : public ItemHandleBase
{
private:
	Index index; //index of item
public:
	SensorIndex() { index = EXUstd::InvalidIndex; }
	SensorIndex(Index indexInit) { index = indexInit; }
	//! operator to convert (explicitly) to Index; how to convert with pybind11?
	explicit operator Index() const
	{
		return index;
	}
	Index GetIndex() const
	{
		return index;
	}
	void SetIndex(Index indexInit)
	{
		index = indexInit;
	}
	STDstring GetTypeString() const
	{
		return STDstring("SensorIndex");
	}
	//! operators for computation with index, e.g., when used in FEM or other modules
	friend Index operator+(Index a, const SensorIndex& b)
	{
		return a + b.index;
	}
	friend Index operator+(const SensorIndex& a, Index b)
	{
		return a.index + b;
	}
	friend Index operator-(Index a, const SensorIndex& b)
	{
		return a - b.index;
	}
	friend Index operator-(const SensorIndex& a, Index b)
	{
		return a.index - b;
	}
	friend Index operator*(Index a, const SensorIndex& b)
	{
		return a * b.index;
	}
	friend Index operator*(const SensorIndex& a, Index b)
	{
		return a.index*b;
	}
	friend Index operator-(const SensorIndex& a)
	{
		return -a.index;
	}
};

//! the index of a material item (#3522)
class MaterialIndex : public ItemHandleBase
{
private:
	Index index; //index of item
public:
	MaterialIndex() { index = EXUstd::InvalidIndex; }
	MaterialIndex(Index indexInit) { index = indexInit; }
	//! operator to convert (explicitly) to Index; how to convert with pybind11?
	explicit operator Index() const
	{
		return index;
	}
	Index GetIndex() const
	{
		return index;
	}
	void SetIndex(Index indexInit)
	{
		index = indexInit;
	}
	STDstring GetTypeString() const
	{
		return STDstring("MaterialIndex");
	}
	//! operators for computation with index, e.g., when used in FEM or other modules
	friend Index operator+(Index a, const MaterialIndex& b)
	{
		return a + b.index;
	}
	friend Index operator+(const MaterialIndex& a, Index b)
	{
		return a.index + b;
	}
	friend Index operator-(Index a, const MaterialIndex& b)
	{
		return a - b.index;
	}
	friend Index operator-(const MaterialIndex& a, Index b)
	{
		return a.index - b;
	}
	friend Index operator*(Index a, const MaterialIndex& b)
	{
		return a * b.index;
	}
	friend Index operator*(const MaterialIndex& a, Index b)
	{
		return a.index*b;
	}
	friend Index operator-(const MaterialIndex& a)
	{
		return -a.index;
	}
};



#endif
