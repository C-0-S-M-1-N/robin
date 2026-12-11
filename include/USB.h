#ifndef USB_h
#define USB_h 

#include <functional>
#include <istream>
#include <streambuf>
#include <iostream>
#define uout std::cout

class USBbuffer : public std::streambuf {
    std::function<int()> next_;
    char ch;
public:
    explicit USBbuffer(std::function<int()> f);
protected:
    int_type underflow();

};

class USBStream : public std::istream {
    USBbuffer buf;
public:
    explicit USBStream(std::function<int()> f);
       
};

extern USBStream uin;

#endif
