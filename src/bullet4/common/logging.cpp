/*
Copyright (c) 2013 Advanced Micro Devices, Inc.  

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose, 
including commercial applications, and to alter it and redistribute it freely, 
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/
//Originally written by Erwin Coumans

#include "logging.h"
#include "scalar.h"

#include <stdio.h>
#include <stdarg.h>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif  //_WIN32

bool b4_IsCrossPlatformDeterministic()
{
#if defined(B4_CROSS_PLATFORM_DETERMINISTIC)
	return true;
#else
	return false;
#endif
}

void b4_PrintfFuncDefault(const char* msg)
{
#ifdef _WIN32
	OutputDebugStringA(msg);
#endif
	printf("%s", msg);
	//is this portable?
	fflush(stdout);
}

void b4_WarningMessageFuncDefault(const char* msg)
{
#ifdef _WIN32
	OutputDebugStringA(msg);
#endif
	printf("%s", msg);
	//is this portable?
	fflush(stdout);
}

void b4_ErrorMessageFuncDefault(const char* msg)
{
#ifdef _WIN32
	OutputDebugStringA(msg);
#endif
	printf("%s", msg);

	//is this portable?
	fflush(stdout);
}

static b4_PrintfFunc* b4_s_printfFunc = b4_PrintfFuncDefault;
static b4_WarningMessageFunc* b4_s_warningMessageFunc = b4_WarningMessageFuncDefault;
static b4_ErrorMessageFunc* b4_s_errorMessageFunc = b4_ErrorMessageFuncDefault;

///The developer can route b4_Printf output using their own implementation
void b4_SetCustomPrintfFunc(b4_PrintfFunc* printfFunc)
{
	b4_s_printfFunc = printfFunc;
}
void b4_SetCustomWarningMessageFunc(b4_PrintfFunc* warningMessageFunc)
{
	b4_s_warningMessageFunc = warningMessageFunc;
}
void b4_SetCustomErrorMessageFunc(b4_PrintfFunc* errorMessageFunc)
{
	b4_s_errorMessageFunc = errorMessageFunc;
}

//#define B4_MAX_DEBUG_STRING_LENGTH 2048
#define B4_MAX_DEBUG_STRING_LENGTH 32768

void b4_OutputPrintfVarArgsInternal(const char* str, ...)
{
	char strDebug[B4_MAX_DEBUG_STRING_LENGTH] = {0};
	va_list argList;
	va_start(argList, str);
#ifdef _MSC_VER
	vsprintf_s(strDebug, B4_MAX_DEBUG_STRING_LENGTH, str, argList);
#else
	vsnprintf(strDebug, B4_MAX_DEBUG_STRING_LENGTH, str, argList);
#endif
	(b4_s_printfFunc)(strDebug);
	va_end(argList);
}
void b4_OutputWarningMessageVarArgsInternal(const char* str, ...)
{
	char strDebug[B4_MAX_DEBUG_STRING_LENGTH] = {0};
	va_list argList;
	va_start(argList, str);
#ifdef _MSC_VER
	vsprintf_s(strDebug, B4_MAX_DEBUG_STRING_LENGTH, str, argList);
#else
	vsnprintf(strDebug, B4_MAX_DEBUG_STRING_LENGTH, str, argList);
#endif
	(b4_s_warningMessageFunc)(strDebug);
	va_end(argList);
}
void b4_OutputErrorMessageVarArgsInternal(const char* str, ...)
{
	char strDebug[B4_MAX_DEBUG_STRING_LENGTH] = {0};
	va_list argList;
	va_start(argList, str);
#ifdef _MSC_VER
	vsprintf_s(strDebug, B4_MAX_DEBUG_STRING_LENGTH, str, argList);
#else
	vsnprintf(strDebug, B4_MAX_DEBUG_STRING_LENGTH, str, argList);
#endif
	(b4_s_errorMessageFunc)(strDebug);
	va_end(argList);
}

void b4_EnterProfileZoneDefault(const char* name)
{
}
void b4_LeaveProfileZoneDefault()
{
}
static b4_EnterProfileZoneFunc* b4_s_enterFunc = b4_EnterProfileZoneDefault;
static b4_LeaveProfileZoneFunc* b4_s_leaveFunc = b4_LeaveProfileZoneDefault;
void b4_EnterProfileZone(const char* name)
{
	(b4_s_enterFunc)(name);
}
void b4_LeaveProfileZone()
{
	(b4_s_leaveFunc)();
}

void b4_SetCustomEnterProfileZoneFunc(b4_EnterProfileZoneFunc* enterFunc)
{
	b4_s_enterFunc = enterFunc ? enterFunc : b4_EnterProfileZoneDefault;
}
void b4_SetCustomLeaveProfileZoneFunc(b4_LeaveProfileZoneFunc* leaveFunc)
{
	b4_s_leaveFunc = leaveFunc ? leaveFunc : b4_LeaveProfileZoneDefault;
}
int b4_HasCustomProfileZoneFunc()
{
	return b4_s_enterFunc != b4_EnterProfileZoneDefault ? 1 : 0;
}

#ifndef _MSC_VER
#undef vsprintf_s
#endif
