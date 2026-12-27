#pragma once
#include <Arduino.h>
struct Preferences { static String& val(){static String v;return v;} void begin(const char*,bool){} void end(){}
 String getString(const char*,const char*d){return val().length()?val():String(d);} void putString(const char*,const char*v){val()=String(v);} };
