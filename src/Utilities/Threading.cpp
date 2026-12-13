/** ***********************************************************************************************
* @file			Threading.cpp
* @brief		Implementation of micro-multithreading tools, taken and adapted from NGsolve project; thanks to Joachim Schöberl!!!
* @details		Details:
*               This file adapts / duplicates parts of NGsolve: https://github.com/NGSolve/ngsolve ; see also https://ngsolve.org/ 
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2022-07-11 (created)
* @copyright	This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
* 				
*
************************************************************************************************ */

#include "Utilities/BasicDefinitions.h"
#include "Linalg/Use_avx.h"
#include "Linalg/Vector.h" 
#include "Linalg/SlimVector.h" 
#include "Utilities/Parallel.h"

#include <thread> //needed on MacOS, automatic elsewhere
#include <chrono>
#include <vector>
#if defined(_WIN32)
	#ifndef NOMINMAX
		#define NOMINMAX
	#endif
	#ifndef WIN32_LEAN_AND_MEAN
		#define WIN32_LEAN_AND_MEAN
	#endif
	#include <windows.h>
#elif defined(__linux__)
	#include <sched.h>
	#include <pthread.h>
	#include <fstream>
	#include <map>
	#include <utility>
#endif


#define MEMORY_ORDER_SYNCLOAD std::memory_order_acquire //a worker must see the job (func) before it runs it, the main thread the results; relaxed crashed on ARM; free on x86 (#3499)
#define MEMORY_ORDER_SYNCSTORE std::memory_order_seq_cst

//#define PRINTDEBUGINFORMATION

//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//TRACE OF THE PARALLEL REGIONS (#3501), for measuring the threading, off in the released modules:
//  build with EXUDYN_TRACE_PARALLEL defined (uncomment the next line, or add it to the compiler flags in setup.py);
//  then every computation that releases its threads (the end of a solver) prints to stderr, per call site of
//  ParallelFor, the number of regions, their total and mean time; if the environment variable
//  EXUDYN_PARALLEL_TRACE names a file, every task is appended to it as a line
//      region,site,thread,task,start_us,end_us
//  with the times since the first region of the computation - one bar per task and thread, as in a Paje trace,
//  to see the start of a region, the load balance and the waiting at its end. The site is the type name of the
//  lambda of ParallelFor, which names the enclosing function (MSVC; mangled with gcc). The tasks of up to 2 million
//  are kept; the overhead is two clock readings per task.
//#define EXUDYN_TRACE_PARALLEL
#ifdef EXUDYN_TRACE_PARALLEL
#include <map>
#include <string>
#include <cstdio>
#include <cstdlib>
namespace ExuThreading {
	struct TraceTask { int region; int thread; int task; double start; double end; };
	struct TraceSite { Index count = 0; double time = 0.; };
	static std::map<std::string, TraceSite> traceSites;		//!< per call site: regions and their time
	static std::vector<std::string> traceRegionSites;		//!< the site of each region
	static std::vector<TraceTask> traceTasks[256];			//!< the tasks of each thread
	static std::chrono::steady_clock::time_point traceStart;
	static bool traceStarted = false;
	static const size_t traceMaxTasks = 2000000;
	static inline double TraceTime() { return std::chrono::duration<double>(std::chrono::steady_clock::now() - traceStart).count(); }
	//! the function that calls ParallelFor, from the type name of its lambda: the last "__cdecl X::F(" that is not
	//! ParallelFor itself (MSVC); other compilers: the whole (mangled) name
	static std::string TraceSiteName(const char* typeName)
	{
		std::string name(typeName), site;
		size_t position = 0;
		while ((position = name.find("__cdecl ", position)) != std::string::npos)
		{
			position += 8;
			size_t end = name.find('(', position);
			std::string candidate = name.substr(position, end == std::string::npos ? std::string::npos : end - position);
			if (candidate.find("ParallelFor") == std::string::npos) { site = candidate; }
		}
		return site.size() ? site : name;
	}
}
#endif

#include "Main/Experimental.h"
extern PySpecial pySpecial;			//! special features; affects exudyn globally; treat with care

namespace ExuThreading {
	TaskManager* task_manager = nullptr;
	int TaskManager::num_threads = 1;
	int TaskManager::max_threads = std::thread::hardware_concurrency();
	std::atomic<bool> TaskManager::isRunning{ false };
	std::atomic<bool> TaskManager::jobIsRunning{ false };
	std::atomic<bool> TaskManager::workersSuspended{ false };
	std::mutex TaskManager::suspendMutex;
	std::condition_variable TaskManager::suspendCondition;
	//bool TaskManager::isRunning = false;
	bool TaskManager::loadBalancing = false;

	thread_local int TaskManager::thread_id;

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//the placement of the threads and the waiting of the workers (#3494, docs/dev/internals/parallelRegions.md section 6):
	//- a worker spinning on the second logical processor of the main thread's core slows the main thread by up to 50 %,
	//  and threads on different dies pay more for every parallel task; with special.solver.multithreading.pinThreadsToCores, the main
	//  thread and the workers of a computation each get a physical core of their own, those sharing the L3 cache of the
	//  main thread first; AcquireWorkers pins the main thread to its current core and ReleaseWorkers restores its
	//  previous affinity; a worker takes its core at its next task (pinGeneration);
	//- a worker without a task for special.solver.multithreading.workersIdleSpinTime sleeps until the next task wakes it
	static std::atomic<Index> sleepingWorkers{ 0 };		//!< workers sleeping on suspendCondition until the next task
	static std::atomic<double> idleSpinTime{ -1. };		//!< copy of special.solver.multithreading.workersIdleSpinTime, read by the workers
	static std::vector<std::vector<Index>> topologyCores; //!< the logical processors of each core allowed for the process
	static std::vector<Index> topologyL3;				//!< the L3 cache of each core of topologyCores; -1: unknown
	static std::vector<std::vector<Index>> coreOrder;	//!< the cores in the order of use; [0]: the main thread's core
	static std::atomic<Index> pinGeneration{ 0 };		//!< changes with every placement; a worker compares it at each task
	static bool threadsPinned = false;					//!< the placement in coreOrder is active
	static thread_local Index workerPinGeneration = 0;	//!< the placement this worker has applied

#if defined(_WIN32)
	static DWORD_PTR mainPreviousAffinity = 0;			//!< the affinity of the main thread before AcquireWorkers

	static DWORD_PTR AffinityMask(const std::vector<Index>& processors)
	{
		DWORD_PTR mask = 0;
		for (Index i : processors) { mask |= ((DWORD_PTR)1) << i; }
		return mask;
	}

	//once per process: the cores of processor group 0 allowed for the process, with the index of their L3 cache
	static bool ReadTopology()
	{
		DWORD_PTR processMask = 0, systemMask = 0;
		if (!GetProcessAffinityMask(GetCurrentProcess(), &processMask, &systemMask)) { return false; }
		std::vector<DWORD_PTR> l3Masks;
		for (LOGICAL_PROCESSOR_RELATIONSHIP relation : { RelationCache, RelationProcessorCore })
		{
			DWORD length = 0;
			GetLogicalProcessorInformationEx(relation, nullptr, &length);
			std::vector<char> buffer(length);
			if (!GetLogicalProcessorInformationEx(relation, (PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX)buffer.data(), &length)) { return false; }
			for (DWORD offset = 0; offset < length;)
			{
				auto info = (PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX)(buffer.data() + offset);
				if (relation == RelationCache && info->Cache.Level == 3 && info->Cache.GroupMask.Group == 0)
				{
					l3Masks.push_back(info->Cache.GroupMask.Mask);
				}
				else if (relation == RelationProcessorCore && info->Processor.GroupMask[0].Group == 0)
				{
					DWORD_PTR mask = info->Processor.GroupMask[0].Mask & processMask;
					if (mask)
					{
						std::vector<Index> processors;
						for (Index i = 0; i < (Index)(8 * sizeof(DWORD_PTR)); i++) { if (mask & (((DWORD_PTR)1) << i)) { processors.push_back(i); } }
						Index l3 = -1;
						for (size_t k = 0; k < l3Masks.size(); k++) { if (l3Masks[k] & mask) { l3 = (Index)k; } }
						topologyCores.push_back(processors);
						topologyL3.push_back(l3);
					}
				}
				offset += info->Size;
			}
		}
		return topologyCores.size() != 0;
	}

	//the logical processor of the calling thread; -1 outside processor group 0
	static Index CurrentProcessor()
	{
		PROCESSOR_NUMBER current;
		GetCurrentProcessorNumberEx(&current);
		return current.Group == 0 ? (Index)current.Number : -1;
	}

	static void PinCurrentThread(const std::vector<Index>& processors) { SetThreadAffinityMask(GetCurrentThread(), AffinityMask(processors)); }
	static void PinMainThread() { mainPreviousAffinity = SetThreadAffinityMask(GetCurrentThread(), AffinityMask(coreOrder[0])); }
	static void UnpinMainThread() { if (mainPreviousAffinity) { SetThreadAffinityMask(GetCurrentThread(), mainPreviousAffinity); mainPreviousAffinity = 0; } }
	static void UnpinCurrentThread()
	{
		DWORD_PTR processMask = 0, systemMask = 0;
		if (GetProcessAffinityMask(GetCurrentProcess(), &processMask, &systemMask)) { SetThreadAffinityMask(GetCurrentThread(), processMask); }
	}

#elif defined(__linux__)
	static cpu_set_t mainPreviousAffinity;
	static bool mainPreviousAffinityStored = false;

	static Index ReadIndexFile(const std::string& fileName)
	{
		std::ifstream file(fileName);
		Index value = -1;
		if (file) { file >> value; }
		return file ? value : -1;
	}

	//once per process: the cores of the logical processors allowed for the calling thread (sysfs), with their L3 cache
	static bool ReadTopology()
	{
		cpu_set_t allowed;
		if (pthread_getaffinity_np(pthread_self(), sizeof(cpu_set_t), &allowed) != 0) { return false; }
		std::map<std::pair<Index, Index>, std::vector<Index>> cores; //(package, core) -> logical processors
		std::map<std::pair<Index, Index>, Index> coreL3;
		for (Index i = 0; i < CPU_SETSIZE; i++)
		{
			if (!CPU_ISSET(i, &allowed)) { continue; }
			std::string path = "/sys/devices/system/cpu/cpu" + std::to_string(i) + "/";
			std::pair<Index, Index> key(ReadIndexFile(path + "topology/physical_package_id"), ReadIndexFile(path + "topology/core_id"));
			if (key.first < 0 || key.second < 0) { return false; }
			cores[key].push_back(i);
			Index l3 = ReadIndexFile(path + "cache/index3/id");
			coreL3[key] = l3 < 0 ? -1 : 1000000 * key.first + l3; //the id of a cache is unique within its package
		}
		for (auto& item : cores)
		{
			topologyCores.push_back(item.second);
			topologyL3.push_back(coreL3[item.first]);
		}
		return topologyCores.size() != 0;
	}

	//the logical processor of the calling thread
	static Index CurrentProcessor() { return (Index)sched_getcpu(); }

	static void PinCurrentThread(const std::vector<Index>& processors)
	{
		cpu_set_t set;
		CPU_ZERO(&set);
		for (Index i : processors) { CPU_SET(i, &set); }
		pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &set);
	}
	static void PinMainThread()
	{
		mainPreviousAffinityStored = pthread_getaffinity_np(pthread_self(), sizeof(cpu_set_t), &mainPreviousAffinity) == 0;
		PinCurrentThread(coreOrder[0]);
	}
	static void UnpinMainThread()
	{
		if (mainPreviousAffinityStored) { pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &mainPreviousAffinity); mainPreviousAffinityStored = false; }
	}
	static void UnpinCurrentThread()
	{
		cpu_set_t set;
		CPU_ZERO(&set);
		for (const std::vector<Index>& core : coreOrder) { for (Index i : core) { CPU_SET(i, &set); } }
		if (coreOrder.size()) { pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &set); }
	}

#else //macOS and others: no placement (Apple silicon has one logical processor per core)
	static bool ReadTopology() { return false; }
	static Index CurrentProcessor() { return -1; }
	static void PinCurrentThread(const std::vector<Index>& processors) {}
	static void PinMainThread() {}
	static void UnpinMainThread() {}
	static void UnpinCurrentThread() {}
#endif

	//coreOrder from the topology, read once: the core of the main thread, the cores sharing its L3 cache, the others;
	//false if the topology or the processor of the main thread is unknown
	static bool ComputeCoreOrder()
	{
		static bool topologyRead = false, topologyAvailable = false;
		if (!topologyRead) { topologyAvailable = ReadTopology(); topologyRead = true; }
		Index cpu = CurrentProcessor();
		if (!topologyAvailable || cpu < 0) { return false; }
		Index mainCore = -1;
		for (Index k = 0; k < (Index)topologyCores.size(); k++)
		{
			for (Index i : topologyCores[k]) { if (i == cpu) { mainCore = k; } }
		}
		if (mainCore < 0) { return false; }
		coreOrder.clear();
		coreOrder.push_back(topologyCores[mainCore]);
		for (Index pass = 1; pass < 3; pass++)
		{
			for (Index k = 0; k < (Index)topologyCores.size(); k++)
			{
				bool sameL3 = topologyL3[k] >= 0 && topologyL3[k] == topologyL3[mainCore];
				if (k != mainCore && (pass == 1) == sameL3) { coreOrder.push_back(topologyCores[k]); }
			}
		}
		return true;
	}

	//poolMutex is locked, no task runs: the placement of a computation with numberOfThreads threads, main thread included
	static void PlaceThreads(Index numberOfThreads)
	{
		idleSpinTime.store(pySpecial.solver.multithreading.workersIdleSpinTime, std::memory_order_relaxed);
		bool pin = pySpecial.solver.multithreading.pinThreadsToCores && numberOfThreads > 1 && ComputeCoreOrder() &&
			(Index)coreOrder.size() >= numberOfThreads;
		if (pin) { PinMainThread(); }
		if (pin || threadsPinned) { pinGeneration.fetch_add(1, std::memory_order_relaxed); } //the workers follow at their next task
		threadsPinned = pin;
	}

	//poolMutex is locked: the main thread gets its previous affinity back; the workers keep theirs until the next placement
	static void UnplaceMainThread()
	{
		if (threadsPinned) { UnpinMainThread(); }
	}

	const std::function<void(TaskInfo&)>* TaskManager::func;

	static std::mutex copyex_mutex;
	static std::mutex printexception_mutex;

	Exception::Exception(const std::string& s)
		: m_what(s)
	{
		{
			std::lock_guard<std::mutex> guard(printexception_mutex);
		}
	}

	Exception::Exception(const char* s)
		: m_what(s)
	{
		{
			std::lock_guard<std::mutex> guard(printexception_mutex);
		}
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//persistent workers (#3437): they are a task manager that is detached from task_manager while no computation uses
	//it; then num_threads is 1, so that code outside a computation runs serially, and the workers sleep
	std::mutex TaskManager::poolMutex;
	TaskManager* TaskManager::parkedManager = nullptr;
	Index TaskManager::persistentNumberOfThreads = 0;
	Index TaskManager::ticketCounter = 0;
	Index TaskManager::attachedTicket = 0;

	//poolMutex is locked and no task manager is attached
	void TaskManager::StartPersistentLocked()
	{
		num_threads = persistentNumberOfThreads;
		EnterTaskManager();
		ParkLocked();
	}

	//poolMutex is locked; the attached task manager becomes the parked one
	void TaskManager::ParkLocked()
	{
		SuspendWorkers();
		parkedManager = task_manager;
		task_manager = nullptr;
		num_threads = 1;
	}

	//poolMutex is locked and no task manager is attached
	void TaskManager::StopParkedLocked()
	{
		if (parkedManager)
		{
			task_manager = parkedManager;
			parkedManager = nullptr;
			ExitTaskManager(1);
			num_threads = 1;
		}
	}

	bool TaskManager::SetPersistentWorkers(Index numberOfThreads)
	{
		std::lock_guard<std::mutex> lock(poolMutex);
		if (task_manager) { return false; }
		StopParkedLocked();
		persistentNumberOfThreads = numberOfThreads > 1 ? numberOfThreads : 0;
		if (persistentNumberOfThreads) { StartPersistentLocked(); }
		return true;
	}

	WorkersAcquired TaskManager::AcquireWorkers(Index numberOfThreads, bool takeOver, STDstring& message, Index& ticket,
		Index loadBalancingMode)
	{
		bool balance = loadBalancingMode < 0 ? pySpecial.solver.multiThreadingLoadBalancing : (loadBalancingMode != 0);
		std::lock_guard<std::mutex> lock(poolMutex);
		ticket = ++ticketCounter;
		if (task_manager) //another computation uses the threads, or one did not release them
		{
			if (!takeOver) { return workersBusy; }
			message = "TaskManager already/still running from previous computation; this may indicate a recursive/parallel solver call with numberOfThreads>1; exiting task manager now";
			ExitTaskManager(1);
			num_threads = 1;
		}
		if (parkedManager)
		{
			if (numberOfThreads == persistentNumberOfThreads)
			{
				PlaceThreads(numberOfThreads);
				task_manager = parkedManager;
				parkedManager = nullptr;
				num_threads = numberOfThreads;
				loadBalancing = balance;
				attachedTicket = ticket;
				return workersPersistent; //the first job wakes them
			}
			if (message.size()) { message += "; "; }
			message += "numberOfThreads = " + std::to_string(numberOfThreads) + " differs from the " +
				std::to_string(persistentNumberOfThreads) + " persistent threads of exudyn.special.solver.multithreading.StartPersistentThreads; " +
				"this computation uses " + std::to_string(numberOfThreads) + " thread(s), and the persistent threads start again after it";
			StopParkedLocked();
		}
		if (numberOfThreads > 1)
		{
			PlaceThreads(numberOfThreads);
			num_threads = numberOfThreads;
			EnterTaskManager();
			loadBalancing = balance; //read by the workers at every job
			attachedTicket = ticket;
			return workersOwn;
		}
		num_threads = 1;
		return workersSerial;
	}

#ifdef EXUDYN_TRACE_PARALLEL
	//! the summary per call site to stderr, the tasks to the file of EXUDYN_PARALLEL_TRACE; then the trace starts anew (#3501)
	static void TraceReport()
	{
		if (traceRegionSites.empty()) { return; }
		Index regions = 0;
		double time = 0.;
		for (auto& item : traceSites) { regions += item.second.count; time += item.second.time; }
		fprintf(stderr, "parallel trace: %d threads, %d regions, %.6f s in regions\n", (int)TaskManager::GetNumThreads(), (int)regions, time);
		for (auto& item : traceSites)
		{
			fprintf(stderr, "  %8d regions %10.6f s %9.3f us per region  %s\n", (int)item.second.count, item.second.time,
				1e6 * item.second.time / (double)std::max((Index)1, item.second.count), item.first.c_str());
		}
		const char* fileName = std::getenv("EXUDYN_PARALLEL_TRACE");
		FILE* file = fileName ? fopen(fileName, "a") : nullptr;
		if (file)
		{
			for (std::vector<TraceTask>& tasks : traceTasks)
			{
				for (const TraceTask& task : tasks)
				{
					fprintf(file, "%d,\"%s\",%d,%d,%.3f,%.3f\n", task.region, traceRegionSites[task.region].c_str(), task.thread, task.task,
						1e6 * task.start, 1e6 * task.end);
				}
			}
			fclose(file);
		}
		fflush(stderr);
		traceSites.clear();
		traceRegionSites.clear();
		for (std::vector<TraceTask>& tasks : traceTasks) { tasks.clear(); }
		traceStarted = false;
	}
#endif

	void TaskManager::ReleaseWorkers(WorkersAcquired acquired, Index ticket)
	{
		std::lock_guard<std::mutex> lock(poolMutex);
#ifdef EXUDYN_TRACE_PARALLEL
		if (task_manager && attachedTicket == ticket) { TraceReport(); }
#endif
		if (task_manager && attachedTicket != ticket) { return; } //another computation took the threads over
		if (acquired == workersPersistent || acquired == workersOwn) { UnplaceMainThread(); }
		if (acquired == workersPersistent && task_manager) { ParkLocked(); }
		else if (acquired == workersOwn && task_manager)
		{
			ExitTaskManager(1);
			num_threads = 1;
		}
		//persistent workers lost or stopped for this computation start again
		if (acquired != workersBusy && acquired != workersNotAcquired && persistentNumberOfThreads > 1 && !parkedManager && !task_manager)
		{
			StartPersistentLocked();
		}
	}

	void TaskManager::ResumeWorkers()
	{
		{
			std::lock_guard<std::mutex> lock(suspendMutex);
			workersSuspended.store(false, std::memory_order_seq_cst);
		}
		suspendCondition.notify_all();
	}

	//! one task of the current job, with its start and end in the trace if EXUDYN_TRACE_PARALLEL (#3501)
	void TaskManager::RunTask(TaskInfo& ti)
	{
#ifdef EXUDYN_TRACE_PARALLEL
		double start = TraceTime();
		(*func)(ti);
		std::vector<TraceTask>& tasks = traceTasks[thread_id & 255];
		if (tasks.size() < traceMaxTasks)
		{
			tasks.push_back({ (int)traceRegionSites.size() - 1, (int)thread_id, (int)ti.task_nr, start, TraceTime() });
		}
#else
		(*func)(ti);
#endif
	}

	void TaskManager::CreateJob(const std::function<void(TaskInfo&)>& afunc, Index numberOfJobTasks)
	{
#ifdef EXUDYN_TRACE_PARALLEL
		if (!traceStarted) { traceStart = std::chrono::steady_clock::now(); traceStarted = true; }
		double traceRegionStart = TraceTime();
		traceRegionSites.push_back(TraceSiteName(afunc.target_type().name())); //before the workers start: they read its index
#endif
		if (WorkersSuspended()) { ResumeWorkers(); } //a job never waits for workers that sleep (#3428)
		func = &afunc;
		ex = nullptr;
		jobIsRunning.store(true, MEMORY_ORDER_SYNCSTORE);

		TaskInfo ti;
		ti.nthreads = GetNumThreads();
		numberOfTasks = numberOfJobTasks;
		ti.thread_nr = 0;
		ti.task_nr = ti.thread_nr;

		if (loadBalancing)
		{
			next_task.store(0, std::memory_order_relaxed);  // Reset shared task index for dynamic load balancing
		}
		//go signal for other sthreads
		for (Index i = 1; i < sync.NumberOfItems(); i++) //not for main thread!
		{
			sync[i]->value.store(0, MEMORY_ORDER_SYNCSTORE);
		}
		//wake the workers sleeping after workersIdleSpinTime: a worker counts itself in sleepingWorkers before it checks
		//its flag again, both seq_cst, so either it sees the flag set above or it is counted here (#3494)
		if (sleepingWorkers.load(std::memory_order_seq_cst))
		{
			{ std::lock_guard<std::mutex> lock(suspendMutex); }
			suspendCondition.notify_all();
		}


		try
		{
			// Execute the task for the main thread
			if (!loadBalancing)
			{
				// Static range splitting
				ti.ntasks = ti.nthreads; //not needed, as ti.task_nr == 0
				RunTask(ti);
			}
			else
			{
				// Dynamic load balancing: main thread grabs tasks
				ti.ntasks = numberOfTasks.load(std::memory_order_relaxed);
				while (true)
				{
					Index task_id = next_task.fetch_add(1, std::memory_order_relaxed);
					if (task_id >= ti.ntasks) { break; }
					ti.task_nr = task_id;
					RunTask(ti);
				}
			}
		}
		catch (const Exception& e)
		{
			std::lock_guard<std::mutex> guard(copyex_mutex);
			if (ex) { delete ex; }
			ex = new Exception(e);
		}

		// Wait for other threads to finish, also after an exception, which the threads may raise as well (#3229)
		for (Index i = 1; i < sync.NumberOfItems(); i++)
		{
			while (!sync[i]->value.load(MEMORY_ORDER_SYNCLOAD))
			{
				std::this_thread::yield();
			}
		}
		jobIsRunning.store(false, MEMORY_ORDER_SYNCSTORE);
#ifdef EXUDYN_TRACE_PARALLEL
		TraceSite& site = traceSites[traceRegionSites.back()];
		site.count++;
		site.time += TraceTime() - traceRegionStart;
#endif

		if (ex) throw Exception(*ex);
	}

	void TaskManager::Loop(Index threadID)
	{
		thread_id = threadID;

		//sync[thread_id] = new std::atomic_int(1);
		sync[thread_id] = new PaddedAtomicInt();
		sync[thread_id]->value.store(1, MEMORY_ORDER_SYNCSTORE);

		TaskInfo ti;
		ti.nthreads = GetNumThreads();
		ti.thread_nr = thread_id;
		ti.task_nr = ti.thread_nr;

		active_workers++;
		bool stop = !isRunning;
		while (!stop)
		{
			auto idleStart = std::chrono::steady_clock::now();
			Index idleChecks = 0;
			while (sync[thread_id]->value.load(MEMORY_ORDER_SYNCLOAD) && !stop)
			{
				//without a task for workersIdleSpinTime: sleep until CreateJob or StopWorkers wakes it (#3494)
				if (++idleChecks >= 16)
				{
					idleChecks = 0;
					double spinTime = idleSpinTime.load(std::memory_order_relaxed);
					if (spinTime >= 0 && std::chrono::duration<double>(std::chrono::steady_clock::now() - idleStart).count() > spinTime)
					{
						std::unique_lock<std::mutex> lock(suspendMutex);
						sleepingWorkers.fetch_add(1, std::memory_order_seq_cst);
						suspendCondition.wait(lock, [this] { return !sync[thread_id]->value.load(std::memory_order_seq_cst) ||
							!isRunning.load(std::memory_order_seq_cst); });
						sleepingWorkers.fetch_sub(1, std::memory_order_seq_cst);
						idleStart = std::chrono::steady_clock::now();
					}
				}
				stop = !isRunning.load(std::memory_order_relaxed);
				if (workersSuspended.load(std::memory_order_relaxed) && !stop) //sleep instead of spinning (#3428)
				{
					std::unique_lock<std::mutex> lock(suspendMutex);
					suspendCondition.wait(lock, [] { return !workersSuspended.load(std::memory_order_seq_cst)
						|| !isRunning.load(std::memory_order_seq_cst); });
					continue;
				}
				std::this_thread::yield();
			}
			if (stop) { break; }

			//the core of this worker in the placement of the current computation (#3494)
			Index generation = pinGeneration.load(std::memory_order_relaxed);
			if (generation != workerPinGeneration)
			{
				workerPinGeneration = generation;
				if (threadsPinned && thread_id < (Index)coreOrder.size()) { PinCurrentThread(coreOrder[thread_id]); }
				else { UnpinCurrentThread(); }
			}

			try
			{
				if (!loadBalancing)
				{
					ti.ntasks = ti.nthreads;
					RunTask(ti);  // Static range assignment
				}
				else
				{
					// Dynamic load balancing: thread grabs tasks
					ti.ntasks = numberOfTasks.load();
					while (true)
					{
						Index task_id = next_task.fetch_add(1, std::memory_order_relaxed); 
						if (task_id >= ti.ntasks) { break; }
						ti.task_nr = task_id;
						RunTask(ti);
					}
				}
			}
			catch (const Exception& e)
			{
				std::lock_guard<std::mutex> guard(copyex_mutex);
				if (ex) { delete ex; }
				ex = new Exception(e);
			}

			sync[thread_id]->value.store(1, MEMORY_ORDER_SYNCSTORE);
		}

		delete sync[thread_id];
		active_workers--;
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	Index EnterTaskManager()
	{
		if (task_manager)
		{
			// task manager already running
			return 0;
		}

		task_manager->SetLoadBalancing(pySpecial.solver.multiThreadingLoadBalancing);
		task_manager = new TaskManager();

#ifndef _WIN32
		// master has maximal priority !
		int policy;
		struct sched_param param;
		pthread_getschedparam(pthread_self(), &policy, &param);
		param.sched_priority = sched_get_priority_max(policy);
		pthread_setschedparam(pthread_self(), policy, &param);
#endif // _WIN32

		task_manager->StartWorkers();

		ParallelFor(RangeIndex(100), [&](Index i) {; });    // startup
		return task_manager->GetNumThreads();
	}


	//! if we exit taskmanager with value != 0, work is stopped and task manager removed
	void ExitTaskManager(Index num_threads)
	{
		if (task_manager && num_threads > 0)
		{
			task_manager->StopWorkers();
			delete task_manager;
			task_manager = nullptr;
		}
	}

	void TaskManager::StartWorkers()
	{
		isRunning.store(true, std::memory_order_relaxed);

#ifdef PRINTDEBUGINFORMATION
		std::cout << "start " << num_threads << " workers ****\n";
#endif

		sync.SetNumberOfItems(num_threads);
		//sync[0] = new std::atomic_int(0); //sync[0] in fact not needed!
		sync[0] = new PaddedAtomicInt();
		sync[0]->value.store(0, MEMORY_ORDER_SYNCSTORE);


		completedThreads.store(num_threads-1);


		//! start (num_threads-1) additional threads (+ main thread)
		for (Index i = 1; i < num_threads; i++)
		{
			std::thread([this, i]() { this->Loop(i); }).detach();
		}

		while (active_workers < num_threads - 1) { ; }
	}

	void TaskManager::StopWorkers()
	{
		{
			std::lock_guard<std::mutex> lock(suspendMutex); //wakes suspended workers, which then see isRunning == false
			isRunning.store(false, std::memory_order_seq_cst);
			workersSuspended.store(false, std::memory_order_seq_cst);
		}
		suspendCondition.notify_all();

		//wait for other threads to stop
		while (active_workers) { ; }

		if (task_manager && num_threads > 0 && sync.NumberOfItems() > 0) //otherwise, do not delete sync!
		{
			delete sync[0]; //free memory for sync
			sync.SetNumberOfItems(0);
		}
	}

};






//with MicroThreading (OLD):
//AVXsize = 4
//AVXRealShift = 2
//vector operations needed = 0.303403, GFlops = 2.6366, result = 2.09011e+10
//factor threads = 1, vector size = 201
//parallel vector operations needed = 0.50916, GFlops = 0.394768, error = 0.00223267
//factor threads = 1, vector size = 401
//parallel vector operations needed = 0.260245, GFlops = 0.770427, error = 0.00157917
//factor threads = 1, vector size = 801
//parallel vector operations needed = 0.140613, GFlops = 1.42412, error = 0.00111658
//factor threads = 1, vector size = 1601
//parallel vector operations needed = 0.0891604, GFlops = 2.24455, error = 0.000789559
//factor threads = 1, vector size = 3201
//parallel vector operations needed = 0.0509337, GFlops = 3.9279, error = 0.000558309
//factor threads = 1, vector size = 6401
//parallel vector operations needed = 0.0485383, GFlops = 4.1211, error = 0.000394734
//factor threads = 1, vector size = 12801
//parallel vector operations needed = 0.0344423, GFlops = 5.80727, error = 0.000279094
//factor threads = 1, vector size = 25601
//parallel vector operations needed = 0.0413064, GFlops = 4.84174, error = 0.000197333
//factor threads = 1, vector size = 51201
//parallel vector operations needed = 0.0268043, GFlops = 7.46116, error = 0.000139527
//factor threads = 1, vector size = 102401
//parallel vector operations needed = 0.0427369, GFlops = 4.67954, error = 9.86343e-05
//factor threads = 1, vector size = 204801
//parallel vector operations needed = 0.0379905, GFlops = 5.26147, error = 6.94446e-05
//factor threads = 1, vector size = 409601
//parallel vector operations needed = 0.0494997, GFlops = 4.03811, error = 4.89937e-05
//factor threads = 1, vector size = 819201
//parallel vector operations needed = 0.149659, GFlops = 1.33561, error = 3.50732e-05
//factor threads = 1, vector size = 1638401
//parallel vector operations needed = 0.199998, GFlops = 0.999434, error = 2.48448e-05

//with MicroThreading (OLD):
//AVXsize = 4
//AVXRealShift = 2
//vector operations needed = 0.29037, GFlops = 2.75494, result = 2.09011e+10
//factor threads = 1, vector size = 801
//parallel vector operations needed = 0.600197, GFlops = 1.33456, error = 0.0178655
//factor threads = 1, vector size = 1601
//parallel vector operations needed = 0.338942, GFlops = 2.36176, error = 0.0126328
//factor threads = 1, vector size = 3201
//parallel vector operations needed = 0.21171, GFlops = 3.77994, error = 0.0089327
//factor threads = 1, vector size = 6401
//parallel vector operations needed = 0.163372, GFlops = 4.89757, error = 0.0063165
//factor threads = 1, vector size = 12801
//parallel vector operations needed = 0.183468, GFlops = 4.36077, error = 0.00446646
//factor threads = 1, vector size = 25601
//parallel vector operations needed = 0.15794, GFlops = 5.06541, error = 0.00315788
//factor threads = 1, vector size = 51201
//parallel vector operations needed = 0.140163, GFlops = 5.70776, error = 0.00223276
//factor threads = 1, vector size = 102401
//parallel vector operations needed = 0.161744, GFlops = 4.94583, error = 0.00157866
//factor threads = 1, vector size = 204801
//parallel vector operations needed = 0.154861, GFlops = 5.16562, error = 0.00111622
//factor threads = 1, vector size = 409601
//parallel vector operations needed = 0.177923, GFlops = 4.49606, error = 0.000789076
//factor threads = 1, vector size = 819201
//parallel vector operations needed = 0.557107, GFlops = 1.43516, error = 0.000555557
//factor threads = 1, vector size = 1638401
//parallel vector operations needed = 0.75907, GFlops = 1.05331, error = 0.00039195





//AVX2 with ngstd::TaskManager:
//AVXsize = 4
//AVXRealShift = 2
//vector operations needed = 0.296289, GFlops = 2.69991, result = 2.09011e+10
//factor threads = 1, vector size = 201
//parallel vector operations needed = 0.737914, GFlops = 0.27239, error = 0.00223267
//factor threads = 1, vector size = 401
//parallel vector operations needed = 0.375357, GFlops = 0.534158, error = 0.00157917
//factor threads = 1, vector size = 801
//parallel vector operations needed = 0.237826, GFlops = 0.842002, error = 0.00111658
//factor threads = 1, vector size = 1601
//parallel vector operations needed = 0.16496, GFlops = 1.21318, error = 0.000789559
//factor threads = 1, vector size = 3201
//parallel vector operations needed = 0.117977, GFlops = 1.69577, error = 0.000558309
//factor threads = 1, vector size = 6401
//parallel vector operations needed = 0.0837133, GFlops = 2.38948, error = 0.000394734
//factor threads = 1, vector size = 12801
//parallel vector operations needed = 0.062855, GFlops = 3.18218, error = 0.000279094
//factor threads = 1, vector size = 25601
//parallel vector operations needed = 0.0548018, GFlops = 3.64942, error = 0.000197333
//factor threads = 1, vector size = 51201
//parallel vector operations needed = 0.0455601, GFlops = 4.38961, error = 0.000139527
//factor threads = 1, vector size = 102401
//parallel vector operations needed = 0.0458407, GFlops = 4.3627, error = 9.86343e-05
//factor threads = 1, vector size = 204801
//parallel vector operations needed = 0.0444333, GFlops = 4.49856, error = 6.94446e-05
//factor threads = 1, vector size = 409601
//parallel vector operations needed = 0.0506009, GFlops = 3.95023, error = 4.89937e-05
//factor threads = 1, vector size = 819201
//parallel vector operations needed = 0.14133, GFlops = 1.41432, error = 3.50732e-05
//factor threads = 1, vector size = 1638401
//parallel vector operations needed = 0.194314, GFlops = 1.02867, error = 2.48448e-05








//non-AVX with ngstd::TaskManager:
//vector operations needed = 1.82035, GFlops = 1.09979, result = 3.65422e+09
//	factor threads = 1, vector size = 1001
//	parallel vector operations needed = 3.59688, GFlops = 0.556594, result = 3.65422e+09
//	factor threads = 1, vector size = 2001
//	parallel vector operations needed = 2.66248, GFlops = 0.751556, result = 5.16591e+09
//	factor threads = 1, vector size = 4001
//	parallel vector operations needed = 1.73088, GFlops = 1.15577, result = 7.30434e+09
//	factor threads = 1, vector size = 8001
//	parallel vector operations needed = 1.22093, GFlops = 1.63829, result = 1.03289e+10
//	factor threads = 1, vector size = 16001
//	parallel vector operations needed = 1.01305, GFlops = 1.97436, result = 1.46066e+10
//	factor threads = 1, vector size = 32001
//	parallel vector operations needed = 0.906638, GFlops = 2.20602, result = 2.06564e+10
//	factor threads = 1, vector size = 64001
//	parallel vector operations needed = 0.848137, GFlops = 2.35815, result = 2.92122e+10
//	factor threads = 1, vector size = 128001
//	parallel vector operations needed = 1.08405, GFlops = 1.84494, result = 4.13121e+10
//	factor threads = 1, vector size = 256001
//	parallel vector operations needed = 0.894263, GFlops = 2.23634, result = 5.84202e+10
//	factor threads = 1, vector size = 512001
//	parallel vector operations needed = 1.0294, GFlops = 1.94275, result = 8.26185e+10
//	factor threads = 1, vector size = 1024001
//	parallel vector operations needed = 2.11977, GFlops = 0.943439, result = 1.1684e+11
//	factor threads = 1, vector size = 2048001
//	parallel vector operations needed = 2.21317, GFlops = 0.903159, result = 1.65152e+11
//	factor threads = 1, vector size = 4096001
//	parallel vector operations needed = 2.18703, GFlops = 0.913958, result = 2.3356e+11
//	factor threads = 1, vector size = 8192001
//	parallel vector operations needed = 2.24689, GFlops = 0.889607, result = 3.30304e+11
//	factor threads = 1, vector size = 16384001
//	parallel vector operations needed = 2.21898, GFlops = 0.900795, result = 4.67121e+11

	//pure AVX results, when TaskManager is not running:
	//vector operations needed = 1.51717, GFlops = 1.31837, result = 1.15479e+10
	//	factor threads = 1, vector size = 10001
	//	parallel vector operations needed = 0.469449, GFlops = 4.26074, result = 1.15479e+10
	//	factor threads = 1, vector size = 20001
	//	parallel vector operations needed = 0.605504, GFlops = 3.3032, result = 1.63305e+10
	//	factor threads = 1, vector size = 40001
	//	parallel vector operations needed = 0.647455, GFlops = 3.0891, result = 2.30944e+10
	//	factor threads = 1, vector size = 80001
	//	parallel vector operations needed = 0.6713, GFlops = 2.97933, result = 3.26602e+10
	//	factor threads = 1, vector size = 160001
	//	parallel vector operations needed = 0.663785, GFlops = 3.01304, result = 4.61882e+10
	//	factor threads = 1, vector size = 320001
	//	parallel vector operations needed = 0.704739, GFlops = 2.83794, result = 6.53199e+10
	//	factor threads = 1, vector size = 640001
	//	parallel vector operations needed = 1.50589, GFlops = 1.32812, result = 9.23762e+10
	//	factor threads = 1, vector size = 1280001
	//	parallel vector operations needed = 1.99124, GFlops = 1.00408, result = 1.30598e+11
	//	factor threads = 1, vector size = 2560001
	//	parallel vector operations needed = 2.2307, GFlops = 0.896292, result = 1.84693e+11
	//	factor threads = 1, vector size = 5120001
	//	parallel vector operations needed = 2.34449, GFlops = 0.851701, result = 2.60861e+11
	//	factor threads = 1, vector size = 10240001
	//	parallel vector operations needed = 2.45914, GFlops = 0.811991, result = 3.68913e+11
	//	factor threads = 1, vector size = 20480001
	//	parallel vector operations needed = 2.38116, GFlops = 0.834284, result = 5.19046e+11
	//	Drücken Sie eine beliebige Taste . . .

	//pure AVX results, when TaskManager is running, but ParallelFor not used:
		//vector operations needed = 1.47524, GFlops = 1.35584, result = 1.15479e+10
		//	factor threads = 1, vector size = 10001
		//	parallel vector operations needed = 0.568947, GFlops = 3.51562, result = 1.15479e+10
		//	factor threads = 1, vector size = 20001
		//	parallel vector operations needed = 0.933088, GFlops = 2.14353, result = 1.63305e+10
		//	factor threads = 1, vector size = 40001
		//	parallel vector operations needed = 0.926404, GFlops = 2.15894, result = 2.30944e+10
		//	factor threads = 1, vector size = 80001
		//	parallel vector operations needed = 0.963877, GFlops = 2.07498, result = 3.26602e+10
		//	factor threads = 1, vector size = 160001
		//	parallel vector operations needed = 0.798813, GFlops = 2.50373, result = 4.61882e+10
		//	factor threads = 1, vector size = 320001
		//	parallel vector operations needed = 1.01789, GFlops = 1.96485, result = 6.53199e+10
		//	factor threads = 1, vector size = 640001
		//	parallel vector operations needed = 1.92901, GFlops = 1.0368, result = 9.23762e+10
		//	factor threads = 1, vector size = 1280001
		//	parallel vector operations needed = 2.2352, GFlops = 0.894489, result = 1.30598e+11
		//	factor threads = 1, vector size = 2560001
		//	parallel vector operations needed = 2.39387, GFlops = 0.835199, result = 1.84693e+11
		//	factor threads = 1, vector size = 5120001
		//	parallel vector operations needed = 2.50272, GFlops = 0.797853, result = 2.60861e+11
		//	factor threads = 1, vector size = 10240001
		//	parallel vector operations needed = 2.63581, GFlops = 0.757566, result = 3.68913e+11
		//	factor threads = 1, vector size = 20480001
		//	parallel vector operations needed = 2.64285, GFlops = 0.751673, result = 5.19046e+11

		//factorThreads = 1: (with AVX2)
		//vector operations needed = 1.61493, GFlops = 1.23857, result = 1.15479e+10
		//	factor threads = 1, vector size = 10001
		//	parallel vector operations needed = 0.627708, GFlops = 3.18651, result = 1.15479e+10
		//	factor threads = 1, vector size = 20001
		//	parallel vector operations needed = 0.521897, GFlops = 3.83236, result = 1.63305e+10
		//	factor threads = 1, vector size = 40001
		//	parallel vector operations needed = 0.444163, GFlops = 4.50297, result = 2.30944e+10
		//	factor threads = 1, vector size = 80001
		//	parallel vector operations needed = 0.413542, GFlops = 4.83633, result = 3.26602e+10
		//	factor threads = 1, vector size = 160001
		//	parallel vector operations needed = 0.404306, GFlops = 4.94677, result = 4.61882e+10
		//	factor threads = 1, vector size = 320001
		//	parallel vector operations needed = 0.428432, GFlops = 4.6682, result = 6.53199e+10
		//	factor threads = 1, vector size = 640001
		//	parallel vector operations needed = 1.10868, GFlops = 1.80395, result = 9.23762e+10
		//	factor threads = 1, vector size = 1280001
		//	parallel vector operations needed = 1.78428, GFlops = 1.12054, result = 1.30598e+11
		//	factor threads = 1, vector size = 2560001
		//	parallel vector operations needed = 2.19958, GFlops = 0.908976, result = 1.84693e+11
		//	factor threads = 1, vector size = 5120001
		//	parallel vector operations needed = 2.23269, GFlops = 0.894349, result = 2.60861e+11
		//	factor threads = 1, vector size = 10240001
		//	parallel vector operations needed = 2.28973, GFlops = 0.872068, result = 3.68913e+11
		//	factor threads = 1, vector size = 20480001
		//	parallel vector operations needed = 2.27436, GFlops = 0.873458, result = 5.19046e+11
//factorThreads = 4: (with AVX2)
		//vector operations needed = 1.54754, GFlops = 1.29251, result = 1.15479e+10
		//	factor threads = 4, vector size = 10001
		//	parallel vector operations needed = 0.708955, GFlops = 2.82134, result = 1.15479e+10
		//	factor threads = 4, vector size = 20001
		//	parallel vector operations needed = 0.563439, GFlops = 3.54981, result = 1.63305e+10
		//	factor threads = 4, vector size = 40001
		//	parallel vector operations needed = 0.42293, GFlops = 4.72903, result = 2.30944e+10
		//	factor threads = 4, vector size = 80001
		//	parallel vector operations needed = 0.372774, GFlops = 5.36525, result = 3.26602e+10
		//	factor threads = 4, vector size = 160001
		//	parallel vector operations needed = 0.349975, GFlops = 5.71474, result = 4.61882e+10
		//	factor threads = 4, vector size = 320001
		//	parallel vector operations needed = 0.348699, GFlops = 5.73563, result = 6.53199e+10
		//	factor threads = 4, vector size = 640001
		//	parallel vector operations needed = 1.16103, GFlops = 1.72261, result = 9.23762e+10
		//	factor threads = 4, vector size = 1280001
		//	parallel vector operations needed = 1.88657, GFlops = 1.05979, result = 1.30598e+11
		//	factor threads = 4, vector size = 2560001
		//	parallel vector operations needed = 2.15939, GFlops = 0.925892, result = 1.84693e+11
		//	factor threads = 4, vector size = 5120001
		//	parallel vector operations needed = 2.24028, GFlops = 0.891317, result = 2.60861e+11
		//	factor threads = 4, vector size = 10240001
		//	parallel vector operations needed = 2.31076, GFlops = 0.864133, result = 3.68913e+11
		//	factor threads = 4, vector size = 20480001
		//	parallel vector operations needed = 2.22821, GFlops = 0.891549, result = 5.19046e+11
//factorThreads = 8: (with AVX2)
		//vector operations needed = 1.6235, GFlops = 1.23203, result = 1.15479e+10
		//	factor threads = 8, vector size = 10001
		//	parallel vector operations needed = 0.924971, GFlops = 2.16245, result = 1.15479e+10
		//	factor threads = 8, vector size = 20001
		//	parallel vector operations needed = 0.64933, GFlops = 3.08025, result = 1.63305e+10
		//	factor threads = 8, vector size = 40001
		//	parallel vector operations needed = 0.488869, GFlops = 4.09118, result = 2.30944e+10
		//	factor threads = 8, vector size = 80001
		//	parallel vector operations needed = 0.386593, GFlops = 5.17346, result = 3.26602e+10
		//	factor threads = 8, vector size = 160001
		//	parallel vector operations needed = 0.344094, GFlops = 5.81241, result = 4.61882e+10
		//	factor threads = 8, vector size = 320001
		//	parallel vector operations needed = 0.362734, GFlops = 5.5137, result = 6.53199e+10
		//	factor threads = 8, vector size = 640001
		//	parallel vector operations needed = 1.07776, GFlops = 1.8557, result = 9.23762e+10
		//	factor threads = 8, vector size = 1280001
		//	parallel vector operations needed = 1.76621, GFlops = 1.13201, result = 1.30598e+11
		//	factor threads = 8, vector size = 2560001
		//	parallel vector operations needed = 2.06247, GFlops = 0.969401, result = 1.84693e+11
		//	factor threads = 8, vector size = 5120001
		//	parallel vector operations needed = 2.16103, GFlops = 0.924003, result = 2.60861e+11
		//	factor threads = 8, vector size = 10240001
		//	parallel vector operations needed = 2.19312, GFlops = 0.910483, result = 3.68913e+11
		//	factor threads = 8, vector size = 20480001
		//	parallel vector operations needed = 2.20869, GFlops = 0.899427, result = 5.19046e+11
//factorThreads = 16: (with AVX2)
		//vector operations needed = 1.63806, GFlops = 1.22108, result = 1.15479e+10
		//	factor threads = 16, vector size = 10001
		//	parallel vector operations needed = 1.15682, GFlops = 1.72906, result = 1.15479e+10
		//	factor threads = 16, vector size = 20001
		//	parallel vector operations needed = 0.870734, GFlops = 2.29703, result = 1.63305e+10
		//	factor threads = 16, vector size = 40001
		//	parallel vector operations needed = 0.584415, GFlops = 3.42231, result = 2.30944e+10
		//	factor threads = 16, vector size = 80001
		//	parallel vector operations needed = 0.46117, GFlops = 4.33685, result = 3.26602e+10
		//	factor threads = 16, vector size = 160001
		//	parallel vector operations needed = 0.378161, GFlops = 5.28878, result = 4.61882e+10
		//	factor threads = 16, vector size = 320001
		//	parallel vector operations needed = 0.380567, GFlops = 5.25534, result = 6.53199e+10
		//	factor threads = 16, vector size = 640001
		//	parallel vector operations needed = 1.01258, GFlops = 1.97515, result = 9.23762e+10
		//	factor threads = 16, vector size = 1280001
		//	parallel vector operations needed = 1.77347, GFlops = 1.12737, result = 1.30598e+11
		//	factor threads = 16, vector size = 2560001
		//	parallel vector operations needed = 2.07719, GFlops = 0.962531, result = 1.84693e+11
		//	factor threads = 16, vector size = 5120001
		//	parallel vector operations needed = 2.17081, GFlops = 0.919843, result = 2.60861e+11
		//	factor threads = 16, vector size = 10240001
		//	parallel vector operations needed = 2.19029, GFlops = 0.911662, result = 3.68913e+11
		//	factor threads = 16, vector size = 20480001
		//	parallel vector operations needed = 2.20516, GFlops = 0.900868, result = 5.19046e+11





