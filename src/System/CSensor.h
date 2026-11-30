/** ***********************************************************************************************
* @class        CSensor
* @brief        A sensor is used to measure output variables of nodes, objects and markers
*
* @author       Gerstmayr Johannes
* @date         2020-01-22 (generated)
* @date         2020-01-22 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
				- email: johannes.gerstmayr@uibk.ac.at
				- weblink: https://github.com/jgerstmayr/EXUDYN
				
************************************************************************************************ */
#ifndef CSENSOR__H
#define CSENSOR__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "Linalg/BasicLinalg.h"

#include "Main/OutputVariable.h"
#include "Utilities/AdvancedStuff.h"	//WaitAndLockSemaphore
#include <atomic>


class UserFunctionBase;

//! the lock of the stored data of a sensor: the solver appends rows while the render thread reads them, and a row
//! appended may reallocate the storage (#3237); a copy of a sensor gets a lock of its own, released
class SensorStorageLock
{
public:
	mutable std::atomic_flag flag = ATOMIC_FLAG_INIT;
	SensorStorageLock() {}
	SensorStorageLock(const SensorStorageLock&) {}
	SensorStorageLock& operator=(const SensorStorageLock&) { return *this; }
};

class CSensor
{
protected: 
	ResizableMatrix internalStorage; //!< resizable matrix for internal storage of sensor values; automatically resized by solver
	SensorStorageLock internalStorageLock; //!< taken while the internal storage is changed or read from another thread (#3237)
	Vector continuousReference;			//!< the values of the last write of a sensor with continuousRotation; empty: none
	bool continuousReferenceSetByUser = false; //!< true if continuousReference was set by SetContinuousReference and not yet used
public:
	virtual ~CSensor() {} //added for correct deletion of derived classes

	//! clone object; specifically for copying instances of derived class, for automatic memory management e.g. in ObjectContainer
	virtual CSensor* GetClone() const { return new CSensor(*this); }

	//! determine type of marker in order to decide according action in assembly; to be filled in derived class
	virtual SensorType GetType() const {
		CHECKandTHROWstring("Invalid call to CSensor::GetType");
		return SensorType::_None;
	}

	//! get type dependent index (node, object, load, ...)-index in global lists
	virtual Index GetTypeDependentIndex() const
	{
		switch (GetType())
		{
		//case SensorType::_None:  return 0; //should not occur!
		case SensorType::Node:  return GetNodeNumber();
		case SensorType::Object: return GetObjectNumber();
		case SensorType::Body:  return GetObjectNumber();
		case SensorType::SuperElement:  return GetObjectNumber();
		case SensorType::KinematicTree:  return GetObjectNumber();
		case SensorType::Marker: return GetMarkerNumber();
		case SensorType::Load:  return GetLoadNumber();
		case SensorType::UserFunction:  return 0; //would be several numbers ...
		default: SysError("Sensor::GetTypeDependentIndex: invalid sensor type");  return 0;
		}
	}
	//! the user functions of the item, for the lists of the parallel loops (#2978); the generated items with user functions list them
	virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const {}
	//! check if sensor has object number
	virtual bool HasObjectNumber() const {
		if ((GetType() == SensorType::Object) || 
			(GetType() == SensorType::Body) ||
			(GetType() == SensorType::SuperElement) || 
			(GetType() == SensorType::KinematicTree)
			) {return true;}
		else { return false; }
	}

	//! if object/body Sensor: get object number (otherwise exception)
	virtual Index GetObjectNumber() const {
		CHECKandTHROWstring("Invalid call to CSensor::GetObjectNumber");
		return EXUstd::InvalidIndex;
	}

	//! if object/body Sensor: set object number (otherwise exception)
	virtual void SetObjectNumber(Index objectNumber) {
		CHECKandTHROWstring("Invalid call to CSensor::SetObjectNumber");
	}

	//! if node Sensor: get node number (otherwise exception)
	virtual Index GetNodeNumber() const {
		CHECKandTHROWstring("Invalid call to CSensor::GetNodeNumber");
		return EXUstd::InvalidIndex;
	}

	//! if node Sensor: set node number (otherwise exception)
	virtual void SetNodeNumber(Index nodeNumber) {
		CHECKandTHROWstring("Invalid call to CSensor::SetNodeNumber");
	}

	//! if load Sensor: get load number (otherwise exception)
	virtual Index GetLoadNumber() const {
		CHECKandTHROWstring("Invalid call to CSensor::GetLoadNumber");
		return EXUstd::InvalidIndex;
	}

	//! if load Sensor: set load number (otherwise exception)
	virtual void SetLoadNumber(Index loadNumber) {
		CHECKandTHROWstring("Invalid call to CSensor::SetLoadNumber");
	}

	//! if marker Sensor: get marker number (otherwise exception)
	virtual Index GetMarkerNumber() const {
		CHECKandTHROWstring("Invalid call to CSensor::GetMarkerNumber");
		return EXUstd::InvalidIndex;
	}

	//! if marker Sensor: set marker number (otherwise exception)
	virtual void SetMarkerNumber(Index markerNumber) {
		CHECKandTHROWstring("Invalid call to CSensor::SetMarkerNumber");
	}

	//! if user function Sensor: get sensor number (otherwise exception)
	virtual Index GetSensorNumber(Index localIndex) const {
		CHECKandTHROWstring("Invalid call to CSensor::GetSensorNumber");
		return EXUstd::InvalidIndex;
	}

	//! if node Sensor: set node number (otherwise exception)
	virtual void SetSensorNumber(Index localIndex, Index sensorNumber) {
		CHECKandTHROWstring("Invalid call to CSensor::SetSensorNumber");
	}

	//! if user function Sensor: get number of related sensors
	virtual Index GetNumberOfSensors() const {
		return 0; //ususally no dependent sensors
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//common access functions for all types of sensors; NEED TO BE OVERWRITTEN!

	//! get OutputVariableType for node, body, object and marker sensors; unused for loads
	virtual OutputVariableType GetOutputVariableType() const {
		CHECKandTHROWstring("Invalid call to CSensor::GetOutputVariableType");
		return OutputVariableType::_None;
	}

	//! get sensor values into values vector
	virtual void GetSensorValues(const CSystemData& cSystemData, Vector& values, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("Invalid call to CSensor::GetSensorValues");
	}

	//! get flag which determines if sensor data is written to file
	virtual bool GetWriteToFileFlag() const {
		CHECKandTHROWstring("Invalid call to CSensor::GetWriteToFileFlag");
		return false;
	}

	//! get flag which determines if sensor data is stored internally
	virtual bool GetStoreInternalFlag() const {
		CHECKandTHROWstring("Invalid call to CSensor::GetStoreInternalFlag");
		return false;
	}

	//! get flag continuousRotation: the components of the output are continued beyond +-pi
	virtual bool GetContinuousRotationFlag() const { return false; }

	//! continue values from the reference: each component shifted by the multiple of 2*pi closest to the reference
	//! component; update: the values become the reference; returns false if a component moved by more than 0.9*pi
	//! since the reference, for which the continuation is ambiguous
	bool ContinueRotation(Vector& values, bool update)
	{
		bool unique = true;
		if (continuousReference.NumberOfItems() == values.NumberOfItems())
		{
			for (Index i = 0; i < values.NumberOfItems(); i++)
			{
				Real reference = continuousReference[i];
				values[i] += 2.*EXUstd::pi*std::round((reference - values[i]) / (2.*EXUstd::pi));
				if (std::fabs(values[i] - reference) > 0.9*EXUstd::pi) { unique = false; }
			}
		}
		if (update) { continuousReference = values; continuousReferenceSetByUser = false; }
		return unique;
	}
	//! the reference of ContinueRotation; empty if there is none
	const Vector& GetContinuousReference() const { return continuousReference; }
	//! set the reference of ContinueRotation, e.g. a joint that starts after two turns; it stays at the start of a simulation
	void SetContinuousReference(const Vector& reference) { continuousReference = reference; continuousReferenceSetByUser = true; }
	//! at the start of a simulation that does not append to the sensor data: the reference of the last simulation is
	//! removed, the one set by SetContinuousReference stays
	void ResetContinuousReference() { if (!continuousReferenceSetByUser) { continuousReference.SetNumberOfItems(0); } }

	//! read access to internal storage
	virtual const ResizableMatrix& GetInternalStorage() const { return internalStorage; }

	//! write access to internal storage
	virtual ResizableMatrix& GetInternalStorage() { return internalStorage; }

	//! lock the internal storage while it is changed (solver) or read (renderer, Python); never hold it while waiting for something else (#3237)
	void LockInternalStorage() const { EXUstd::WaitAndLockSemaphore(internalStorageLock.flag); }
	//! release the lock of LockInternalStorage()
	void ReleaseInternalStorage() const { EXUstd::ReleaseSemaphore(internalStorageLock.flag); }

	//! directory and file name for sensor file output
	virtual STDstring GetFileName() const {
		CHECKandTHROWstring("Invalid call to CSensor::FileWritingInterval"); return "";
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	virtual void Print(std::ostream& os) const
	{
		os << "CSensor";
		os << "\n";
	}

	friend std::ostream& operator<<(std::ostream& os, const CSensor& object)
	{
		object.Print(os);
		return os;
	}

};


#endif
