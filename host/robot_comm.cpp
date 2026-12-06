#include "robot_comm.hpp"
#include <windows.h>

struct RobotComm::Impl {
    HANDLE handle = INVALID_HANDLE_VALUE;
    std::string receiveBuffer;
};

RobotComm::RobotComm() : impl(std::make_unique<IMPL>()) {

};

RobotComm::~RobotComm() {
    disconnect();
};

bool RobotComm::connect(const std::string& port, unsigned int baudRate) {
    std::string devicePath = "\\\\.\\" + port;

    impl->handle = CreateFileA(
        devicePath.c_str(),
        GENERIC_READ | GENERIC_WRITE,
        0,
        nullptr,
        OPEN_EXISTING,
        0,
        nullptr
    );

    if (impl->handle == INVALID_HANDLE_VALUE) {
        return false;
    }

    DCB dcb = {};
    dcb.DCBlength = sizeof(DCB);

    if (!GetCommState(impl->handle, &dcb)) {
        disconnect();
        return false;
    }

    dcb.BaudRate = baudRate;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;

    if (!SetCommState(impl->handle, &dcb)) {
        disconnect();
        return false;
    }

    COMMTIMEOUTS timeouts = {};

    timeouts.ReadIntervalTimeout = MAXDWORD;
    timeouts.ReadTotalTimeoutConstant = 5;
    timeouts.ReadTotalTimeoutMultiplier = 0;
    timeouts.WriteTotalTimeoutConstant = 50;
    timeouts.WriteTotalTimeoutMultiplier = 10;

    if (!SetCommTimeouts(impl->handle, &timeouts)) {
        disconnect();
        return false;
    }

    return true;
};

void RobotComm::disconnect() {
    if (impl->handle != INVALID_HANDLE_VALUE) {
        CloseHandle(impl->handle);
        impl->handle = INVALID_HANDLE_VALUE;
    }
};

bool RobotComm::isConnected() const{
    return impl->handle != INVALID_HANDLE_VALUE;
};

bool RobotComm::sendCommand(const std::string& command) {
    if (!isConnected()) {
        return false;
    }

    std::string message = command + "\n";

    DWORD bytesWritten = 0;
    DWORD bytesToWrite = static_cast<DWORD>(message.size());

    BOOL success = WriteFile(
        impl->handle,
        message.c_str(),
        bytesToWrite,
        &bytesWritten,
        nullptr
    );

    return (success && bytesWritten == bytesToWrite) 
    
};

bool RobotComm::receiveMessage(std::string& response) {
    if (!isConnected()) {
        return false;
    }

    auto newlinePos = impl->receiveBuffer.find('\n');

    if (newlinePos != std::string::npos) {
        response = impl->receiveBuffer.substr(0, newlinePos);
        impl->receiveBuffer.erase(0, newlinePos + 1);
        return true;
    }

    char buffer[128];
    DWORD bytesRead = 0;

    BOOL success = ReadFile(
        impl->handle,
        buffer,
        sizeof(buffer),
        &bytesRead,
        nullptr
    );

    if (success && bytesRead > 0) {
        impl->receiveBuffer.append(buffer, bytesRead);
        auto newlinePos = impl->receiveBuffer.find('\n');
        if (newlinePos != std::string::npos) {
            response = impl->receiveBuffer.substr(0, newlinePos);
            impl->receiveBuffer.erase(0, newlinePos + 1);
            return true;
        } else {
            return false;
        }
    } else {
        return false;
    }
};

