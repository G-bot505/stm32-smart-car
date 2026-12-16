#define _WIN32_WINNT 0x0601
#define UNICODE
#define _UNICODE
#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <gdiplus.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cwctype>
#include <sstream>
#include <string>
#include <vector>
#include "../System/chassis.h"

namespace {
struct Position { double x = 0, y = 0; };
struct Pose {
    Position position;
    double yaw, speed, left, right;
};

bool parsePose(const std::string& line, Pose& result) {
    const size_t end = line.find('*');
    if (end == std::string::npos || line.size() != end + 3) return false;
    unsigned char checksum = 0;
    for (size_t i = 0; i < end; ++i) checksum ^= line[i];
    char hex[3];
    std::snprintf(hex, sizeof(hex), "%02X", checksum);
    if (_stricmp(hex, line.c_str() + end + 1) != 0) return false;

    std::istringstream frame(line.substr(0, end));
    std::string field;
    if (!std::getline(frame, field, ',') || field != "$ODOM") return false;
    const char* keys[] = {"x_m=", "y_m=", "yaw_deg=", "speed_mps=", "left_mps=", "right_mps="};
    std::array<double, 6> values{};
    for (size_t i = 0; i < values.size(); ++i) {
        if (!std::getline(frame, field, ',')) return false;
        if (field.rfind(keys[i], 0) == 0) field.erase(0, std::char_traits<char>::length(keys[i]));
        char* after;
        values[i] = std::strtod(field.c_str(), &after);
        if (after == field.c_str() || after != field.data() + field.size() ||
            !std::isfinite(values[i]) || std::abs(values[i]) > 1e6) return false;
    }
    if (!frame.eof()) return false;
    result = {{values[0], values[1]}, values[2], values[3], values[4], values[5]};
    return true;
}

struct MapView {
    RECT area;
    double radius;
    double scale() const {
        return std::max(1L, std::min(area.right-area.left, area.bottom-area.top)-70) / (2*radius);
    }
    POINT pixel(Position p) const {
        return {(area.left+area.right)/2 + std::lround(p.x*scale()),
                (area.top+area.bottom)/2 - std::lround(p.y*scale())};
    }
    Position world(POINT p) const {
        return {(p.x-(area.left+area.right)/2)/scale(), ((area.top+area.bottom)/2-p.y)/scale()};
    }
};

enum { Ports=101, Refresh, Connect, Stop, Home, Slower, Faster };
HWND window, ports, refreshButton, connectButton, stopButton, homeButton;
HWND slowerButton, fasterButton;
int cruiseCmps = 0, requestedCmps = 0;
ULONGLONG lastCruiseReport = 0, requestTime = 0;
std::wstring notice = L"请选择电脑端 CH340 串口并连接";
bool ready = false;
HFONT font;
HANDLE serial = INVALID_HANDLE_VALUE;
std::string pending;
bool discard = false, havePose = false, haveTarget = false;
Pose car{};
Position target;
std::wstring command;
std::wstring yawSource;
std::vector<Position> trail;
ULONGLONG lastPose = 0;
double radius = 2;

bool connected() { return serial != INVALID_HANDLE_VALUE; }
bool fresh() { return connected() && havePose && GetTickCount64()-lastPose < 2000; }
constexpr int margin = 18, panelWidth = 304, topBar = 72, footer = 48;
RECT client() {
    RECT r{};
    GetClientRect(window, &r);
    return r;
}
MapView mapView() {
    RECT r = client();
    return {{margin, topBar + margin + 52, r.right - panelWidth - 2*margin, r.bottom - footer}, radius};
}
void repaintMap() {
    InvalidateRect(window, nullptr, FALSE);
}
int selectedSpeed() { return requestedCmps ? requestedCmps : cruiseCmps; }
void updateSpeedButtons() {
    bool enabled = ready && cruiseCmps != 0;
    EnableWindow(slowerButton, enabled && selectedSpeed() > CRUISE_MIN_CMPS);
    EnableWindow(fasterButton, enabled && selectedSpeed() < CRUISE_MAX_CMPS);
}
void updateStatus() {
    bool next = fresh();
    ULONGLONG now = GetTickCount64();
    bool expired = cruiseCmps && (!connected() || now-lastCruiseReport >= 2000);
    bool timedOut = requestedCmps && now-requestTime >= 1000;
    if (next != ready || expired || timedOut) {
        ready = next;
        if (expired) cruiseCmps = 0;
        if (expired || timedOut) requestedCmps = 0;
        if (timedOut && ready) command = L"调速未确认，请检查回传";
        EnableWindow(homeButton, ready);
        updateSpeedButtons();
        repaintMap();
    }
}
void handleLine(const std::string& line) {
    if (line.rfind("$SPEED_CMPS,",0)==0) {
        const char* value = line.c_str()+12;
        char* end;
        long speed = std::strtol(value,&end,10);
        if (end!=line.data()+line.size() || speed<CRUISE_MIN_CMPS || speed>CRUISE_MAX_CMPS) return;
        lastCruiseReport = GetTickCount64();
        cruiseCmps = static_cast<int>(speed);
        if (requestedCmps == cruiseCmps) requestedCmps = 0;
        updateSpeedButtons();
        repaintMap();
        return;
    }
    if (line == "$YAW,GYRO" || line == "$YAW,ENCODER") {
        yawSource = line == "$YAW,GYRO" ? L"陀螺仪" : L"轮编码器";
        repaintMap();
        return;
    }
    if (line == "$ACK,GOTO") {
        if (haveTarget) command = L"车端已接收目标";
        repaintMap();
        return;
    }
    if (!parsePose(line, car)) return;
    lastPose = GetTickCount64();
    havePose = true;
    Position p = car.position;
    if (trail.empty() || trail.back().x != p.x || trail.back().y != p.y) trail.push_back(p);
    if (trail.size() > 8000) trail.erase(trail.begin(), trail.begin()+1000);
    while (std::max(std::abs(p.x), std::abs(p.y)) > radius) radius *= 2;
    repaintMap();
}
void receive(const char* data, DWORD size) {
    for (DWORD i=0; i<size; ++i) {
        char c = data[i];
        if (c == '\n') {
            if (!pending.empty() && pending.back() == '\r') pending.pop_back();
            if (!discard) handleLine(pending);
            pending.clear();
            discard = false;
        } else if (!discard) {
            if (pending.size() >= 256) discard = true;
            else pending.push_back(c);
        }
    }
}
bool writeLine(const std::string& text) {
    std::string frame = text + "\r\n";
    DWORD written = 0;
    return WriteFile(serial, frame.data(), static_cast<DWORD>(frame.size()), &written, nullptr)
        && written == frame.size();
}
void disconnect(std::wstring reason, bool stopFirst) {
    KillTimer(window, 1);
    if (connected()) {
        if (stopFirst && !writeLine("STOP")) reason = L"已断开，停车指令发送失败";
        CloseHandle(serial);
        serial = INVALID_HANDLE_VALUE;
    }
    EnableWindow(ports, TRUE);
    EnableWindow(stopButton, FALSE);
    EnableWindow(homeButton, FALSE);
    SetWindowTextW(connectButton, L"连接");
    notice = reason;
    EnableWindow(refreshButton, TRUE);
    updateStatus();
    repaintMap();
}
void refreshPorts() {
    if (connected()) return;
    wchar_t selected[64]{};
    GetWindowTextW(ports, selected, 64);
    SendMessageW(ports, CB_RESETCONTENT, 0, 0);
    std::vector<wchar_t> names(32768);
    while (!QueryDosDeviceW(nullptr, names.data(), static_cast<DWORD>(names.size()))) {
        if (GetLastError()!=ERROR_INSUFFICIENT_BUFFER) return;
        names.resize(names.size()*2);
    }
    for (auto name = names.data(); *name; name += wcslen(name)+1) {
        if (wcsncmp(name,L"COM",3)!=0 || !name[3]) continue;
        if (wcsspn(name+3,L"0123456789") != wcslen(name+3)) continue;
        SendMessageW(ports, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(name));
    }
    auto index = SendMessageW(ports, CB_FINDSTRINGEXACT, -1,
                              reinterpret_cast<LPARAM>(*selected ? selected : L"COM3"));
    SendMessageW(ports, CB_SETCURSEL, index == CB_ERR ? 0 : index, 0);
}
void openPort() {
    wchar_t name[64]{};
    if (!GetWindowTextW(ports,name,64)) {
        notice = L"未选择串口，请接入设备后刷新串口";
        repaintMap();
        return;
    }
    std::wstring device = std::wstring(L"\\\\.\\") + name;
    serial = CreateFileW(device.c_str(), GENERIC_READ|GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    DCB settings{};
    settings.DCBlength = sizeof(settings);
    COMMTIMEOUTS timeouts{};
    timeouts.ReadIntervalTimeout = MAXDWORD;
    timeouts.WriteTotalTimeoutConstant = 200;
    if (connected() && GetCommState(serial,&settings)) {
        settings.BaudRate = CBR_115200;
        settings.ByteSize = 8;
        settings.StopBits = ONESTOPBIT;
        settings.Parity = NOPARITY;
        settings.fBinary = TRUE;
        settings.fParity = settings.fOutxCtsFlow = settings.fOutxDsrFlow = FALSE;
        settings.fDsrSensitivity = settings.fOutX = settings.fInX = FALSE;
        settings.fDtrControl = DTR_CONTROL_DISABLE;
        settings.fRtsControl = RTS_CONTROL_DISABLE;
        settings.fAbortOnError = settings.fNull = settings.fErrorChar = FALSE;
        if (SetCommState(serial,&settings) && SetCommTimeouts(serial,&timeouts) &&
            PurgeComm(serial,PURGE_RXCLEAR) && SetTimer(window,1,60,nullptr)) {
            havePose = haveTarget = discard = false;
            pending.clear(); trail.clear(); command.clear(); yawSource.clear(); radius = 2;
            SetWindowTextW(connectButton,L"断开");
            EnableWindow(refreshButton,FALSE);
            EnableWindow(ports,FALSE); EnableWindow(stopButton,TRUE);
            updateStatus(); repaintMap(); return;
        }
    }
    DWORD error = GetLastError();
    disconnect(L"串口打开或配置失败（错误 " + std::to_wstring(error) + L"），请检查端口及占用情况",false);
}
void pollPort() {
    if (!connected()) return;
    char bytes[4096]; DWORD count = 0;
    if (!ReadFile(serial,bytes,sizeof(bytes),&count,nullptr)) {
        disconnect(L"串口读取失败，连接已关闭",false); return;
    }
    receive(bytes,count);
    updateStatus();
}
bool sendCommand(const std::string& text) {
    if (!connected()) return false;
    if (writeLine(text)) return true;
    disconnect(L"指令发送失败，连接已关闭",false);
    return false;
}
void adjustSpeed(int delta) {
    if (!fresh() || !cruiseCmps || GetTickCount64()-lastCruiseReport >= 2000) return;
    int speed = std::clamp(selectedSpeed()+delta, CRUISE_MIN_CMPS, CRUISE_MAX_CMPS);
    if (speed==selectedSpeed() || !sendCommand("SPEED_CMPS,"+std::to_string(speed))) return;
    requestedCmps = speed;
    requestTime = GetTickCount64();
    updateSpeedButtons();
    repaintMap();
}
void sendTarget(Position p) {
    if (!fresh() || std::abs(p.x)>10000 || std::abs(p.y)>10000) return;
    char text[80];
    std::snprintf(text,sizeof(text),"GOTO,%.3f,%.3f",p.x,p.y);
    if (sendCommand(text)) {
        haveTarget = true; target = p;
        command = L"已发送目标，等待车端确认"; repaintMap(); updateStatus();
    }
}

using namespace Gdiplus;
const Color ink(22,39,63), muted(89,110,135), blue(35,99,229), white(255,255,255);
const Color canvas(240,244,249), border(219,227,237), mint(66,232,200), amber(255,191,80);
const Color mapBg(15,30,49), mapText(164,188,211);

void box(Graphics& g, int x, int y, int w, int h, Color color, int radiusPx=0) {
    SolidBrush brush(color);
    if (!radiusPx) {
        g.FillRectangle(&brush,x,y,w,h);
        return;
    }
    int d = 2*radiusPx;
    GraphicsPath path;
    path.AddArc(x,y,d,d,180,90);
    path.AddArc(x+w-d,y,d,d,270,90);
    path.AddArc(x+w-d,y+h-d,d,d,0,90);
    path.AddArc(x,y+h-d,d,d,90,90);
    path.CloseFigure();
    g.FillPath(&brush,&path);
}
void line(Graphics& g, int x, int y, int x2, int y2, Color color, float width=1) {
    Pen pen(color,width);
    g.DrawLine(&pen,x,y,x2,y2);
}
void dot(Graphics& g, int x, int y, int r, Color color) {
    SolidBrush brush(color);
    g.FillEllipse(&brush,x-r,y-r,r*2,r*2);
}
void text(Graphics& g, int x, int y, int width, const std::wstring& value,
          int size, Color color, bool bold=false, StringAlignment align=StringAlignmentNear,
          const wchar_t* family=L"Microsoft YaHei UI") {
    Font face(family,static_cast<REAL>(size),bold ? FontStyleBold : FontStyleRegular,UnitPixel);
    SolidBrush brush(color);
    StringFormat format;
    format.SetAlignment(align);
    format.SetLineAlignment(StringAlignmentCenter);
    format.SetFormatFlags(StringFormatFlagsNoWrap);
    format.SetTrimming(StringTrimmingEllipsisCharacter);
    RectF bounds(static_cast<REAL>(x),static_cast<REAL>(y-size),static_cast<REAL>(width),2.0f*size);
    g.DrawString(value.c_str(),-1,&face,bounds,&format,&brush);
}
std::wstring reading(double value, int precision, const wchar_t* unit=L"") {
    if (!havePose) return L"—";
    wchar_t out[64];
    swprintf(out,64,L"%.*f%ls",precision,value,unit);
    return out;
}
void arrow(Graphics& g, int x, int y, double degrees, float scale, Color color) {
    GraphicsState state = g.Save();
    g.TranslateTransform(static_cast<REAL>(x),static_cast<REAL>(y));
    g.RotateTransform(static_cast<REAL>(-degrees));
    g.ScaleTransform(scale,scale);
    Point points[]={{15,0},{-10,-10},{-5,0},{-10,10}};
    SolidBrush brush(color);
    g.FillPolygon(&brush,points,4);
    g.Restore(state);
}
void drawMap(Graphics& g, const MapView& m) {
    RECT r=m.area;
    int x=r.left, y=r.top, w=r.right-x, h=r.bottom-y;
    box(g,x,y-52,w,h+52,mapBg,14);
    text(g,x+18,y-26,120,L"导航地图",17,white,true);
    line(g,r.right-164,y-26,r.right-145,y-26,mint,3);
    text(g,r.right-139,y-26,50,L"轨迹",13,mapText);
    dot(g,r.right-71,y-26,4,amber);
    text(g,r.right-60,y-26,50,L"目标",13,mapText);
    line(g,x,y-1,r.right,y-1,Color(43,61,82));
    GraphicsState state=g.Save();
    GraphicsPath clip;
    clip.AddRectangle(Rect(x,y,w,h-14));
    clip.AddRectangle(Rect(x+14,y+h-14,w-28,14));
    clip.AddPie(x,y+h-28,28,28,90,90);
    clip.AddPie(x+w-28,y+h-28,28,28,0,90);
    clip.SetFillMode(FillModeWinding);
    g.SetClip(&clip);
    POINT o=m.pixel({});
    double gap=m.scale()*m.radius/4;
    g.SetSmoothingMode(SmoothingModeNone);
    for (int i=1; i*gap/2 < std::max(w,h)/2.0; ++i) {
        int d=std::lround(i*gap/2);
        Color grid = i%2 ? Color(22,40,60) : Color(33,53,74);
        for (int sign : {-1,1}) {
            line(g,o.x+sign*d,y,o.x+sign*d,r.bottom,grid);
            line(g,x,o.y+sign*d,r.right,o.y+sign*d,grid);
        }
    }
    Color axis(65,91,116);
    line(g,x,o.y,r.right,o.y,axis);
    line(g,o.x,y,o.x,r.bottom,axis);
    g.SetSmoothingMode(SmoothingModeAntiAlias);
    text(g,r.right-39,o.y-16,36,L"+X",13,mapText,true);
    text(g,o.x+8,y+17,42,L"+Y",13,mapText,true);
    wchar_t scaleLabel[48];
    swprintf(scaleLabel,48,L"每大格 %g m",m.radius/4);
    text(g,x+14,r.bottom-21,150,scaleLabel,13,mapText);
    Pen origin(mapText,1.5f);
    g.DrawEllipse(&origin,o.x-6,o.y-6,12,12);
    dot(g,o.x,o.y,2,mapText);
    text(g,o.x+9,o.y+18,62,L"原点",12,mapText);
    if (trail.size()>1) {
        std::vector<Point> path;
        path.reserve(trail.size());
        for (auto pos:trail) {
            POINT p=m.pixel(pos);
            path.emplace_back(p.x,p.y);
        }
        Pen track(mint,2.5f);
        track.SetLineJoin(LineJoinRound);
        g.DrawLines(&track,path.data(),static_cast<INT>(path.size()));
    }
    if (haveTarget) {
        POINT t=m.pixel(target);
        Pen ring(amber,2);
        dot(g,t.x,t.y,15,Color(45,255,191,80));
        g.DrawEllipse(&ring,t.x-9,t.y-9,18,18);
        dot(g,t.x,t.y,4,amber);
    }
    if (havePose) {
        POINT p=m.pixel(car.position);
        dot(g,p.x,p.y,21,Color(48,66,232,200));
        arrow(g,p.x,p.y,car.yaw,1.25f,mapBg);
        arrow(g,p.x,p.y,car.yaw,1,ready?mint:mapText);
    }
    g.Restore(state);
}
int speedRow(int height) {
    return (height-126)*40/100 + 34;
}
void drawPanel(Graphics& g, int x, int y, int height) {
    int center=x+panelWidth/2;
    box(g,x,y,panelWidth,height,white,14);
    text(g,x+20,y+27,140,L"车辆状态",17,ink,true);
    text(g,x+144,y+27,140,!havePose ? L"等待数据" : ready ? L"实时数据" : L"上次回传",
         13,ready ? Color(13,130,105) : muted,false,StringAlignmentFar);
    int room=height-126;
    int cy=y+room*40/100;
    int radiusPx=std::min(105,cy-y-56);
    Pen rail(Color(229,236,245),10);
    Pen speed(blue,10);
    for (Pen* pen : {&rail,&speed}) {
        pen->SetStartCap(LineCapRound);
        pen->SetEndCap(LineCapRound);
    }
    Rect arc(center-radiusPx,cy-radiusPx,2*radiusPx,2*radiusPx);
    g.DrawArc(&rail,arc,180.0f,180.0f);
    if (havePose && car.speed!=0)
        g.DrawArc(&speed,arc,270.0f,static_cast<float>(150*std::clamp(car.speed,-0.6,0.6)));
    line(g,center,cy-radiusPx-8,center,cy-radiusPx+8,blue,2);
    text(g,center-90,cy-38,180,reading(car.speed,2),38,ink,true,StringAlignmentCenter,L"Segoe UI");
    text(g,center-75,cy-5,150,L"车速  m/s",13,muted,false,StringAlignmentCenter);
    text(g,center-radiusPx-25,cy+18,50,L"−0.6",12,muted,false,StringAlignmentCenter);
    text(g,center+radiusPx-25,cy+18,50,L"+0.6",12,muted,false,StringAlignmentCenter);
    int row=y+speedRow(height);
    text(g,center-80,row+8,160,requestedCmps ? L"设定中" : L"巡航速度",12,muted,false,StringAlignmentCenter);
    std::wstring setting = selectedSpeed() ? reading(selectedSpeed()/100.0,2,L" m/s") : L"—";
    text(g,center-80,row+28,160,setting,17,blue,true,StringAlignmentCenter);
    int wheels=row+49;
    for (int i=0;i<2;++i) {
        int left=x+18+i*139;
        box(g,left,wheels,129,60,Color(243,247,252),9);
        text(g,left+12,wheels+16,106,i ? L"右轮  m/s" : L"左轮  m/s",12,muted);
        text(g,left+11,wheels+40,107,reading(i ? car.right : car.left,2),21,ink,true,
             StringAlignmentNear,L"Segoe UI");
    }
    int heading=y+room*75/100+50;
    dot(g,x+40,heading,21,Color(231,240,255));
    if (havePose) arrow(g,x+40,heading,car.yaw,0.88f,blue);
    else dot(g,x+40,heading,4,blue);
    text(g,x+70,heading-11,104,L"航向",13,muted);
    text(g,x+69,heading+11,125,reading(car.yaw,1,L"°"),20,ink,true);
    text(g,x+184,heading,100,yawSource,13,muted,false,StringAlignmentFar);
    int position=y+room*91/100+50;
    line(g,x+20,(heading+position)/2,x+panelWidth-20,(heading+position)/2,border);
    text(g,x+19,position-11,250,L"估计位置  /  m",13,muted);
    text(g,x+19,position+13,135,L"X   "+reading(car.position.x,3),17,ink,true);
    text(g,center+5,position+13,135,L"Y   "+reading(car.position.y,3),17,ink,true);
}
void drawDashboard(Graphics& g) {
    RECT r=client();
    g.SetSmoothingMode(SmoothingModeAntiAlias);
    g.SetTextRenderingHint(TextRenderingHintAntiAliasGridFit);
    g.Clear(canvas);
    box(g,0,0,r.right,topBar,white);
    line(g,0,topBar-1,r.right,topBar-1,border);
    box(g,20,16,40,40,blue,11);
    arrow(g,40,36,45,0.96f,white);
    text(g,70,36,152,L"小车地面站",21,ink,true);
    Color signal = ready ? Color(14,145,112) : connected() ? Color(182,112,12) : muted;
    dot(g,214,36,4,signal);
    text(g,224,36,104,ready ? L"已连接" : connected() ? L"等待回传" : L"未连接",14,signal);
    text(g,r.right-368,36,50,L"串口",14,muted);
    drawMap(g,mapView());
    drawPanel(g,r.right-margin-panelWidth,topBar+margin,r.bottom-footer-topBar-margin);
    std::wstring message = notice;
    if (connected()) {
        message = ready ? L"单击地图前往目标点，滚轮缩放" : L"等待有效回传，请检查蓝牙连接";
        if (ready && !command.empty()) message += L"   ·   " + command;
    }
    text(g,margin,r.bottom-24,r.right-2*margin, message,14,muted);
}
void paint() {
    PAINTSTRUCT ps;
    HDC front=BeginPaint(window,&ps);
    RECT r=client();
    if (r.right>0 && r.bottom>0) {
        HDC back=CreateCompatibleDC(front);
        HBITMAP bitmap=CreateCompatibleBitmap(front,r.right,r.bottom);
        auto previous=SelectObject(back,bitmap);
        {
            Graphics g(back);
            drawDashboard(g);
        }
        BitBlt(front,0,0,r.right,r.bottom,back,0,0,SRCCOPY);
        SelectObject(back,previous);
        DeleteObject(bitmap);
        DeleteDC(back);
    }
    EndPaint(window,&ps);
}
void drawButton(const DRAWITEMSTRUCT& item) {
    Graphics g(item.hDC);
    g.SetSmoothingMode(SmoothingModeAntiAlias);
    g.SetTextRenderingHint(TextRenderingHintAntiAliasGridFit);
    int width=item.rcItem.right, height=item.rcItem.bottom;
    bool disabled=(item.itemState & ODS_DISABLED)!=0;
    bool pressed=(item.itemState & ODS_SELECTED)!=0;
    Color fill(232,240,253), label=blue;
    if (item.CtlID==Stop) {
        fill=Color(218,53,67);
        label=white;
    } else if (item.CtlID==Connect && !connected()) {
        fill=blue;
        label=white;
    }
    if (disabled) {
        fill=Color(239,243,248);
        label=Color(132,148,167);
    }
    g.Clear(white);
    box(g,0,0,width-1,height-1,fill,8);
    if (pressed) box(g,0,0,width-1,height-1,Color(35,0,0,0),8);
    wchar_t caption[32]{};
    GetWindowTextW(item.hwndItem,caption,32);
    int offset=item.CtlID==Stop ? 9 : 0;
    if (offset) box(g,width/2-29,height/2-5,10,10,label,2);
    text(g,offset,height/2,width-offset,caption,15,label,true,StringAlignmentCenter);
    if (item.itemState & ODS_FOCUS) {
        Pen focus(label,1);
        focus.SetDashStyle(DashStyleDot);
        g.DrawRectangle(&focus,4,4,width-10,height-10);
    }
}
HWND control(const wchar_t* type,const wchar_t* text,int id,int x,int y,int w,int h,DWORD style=0) {
    HWND child=CreateWindowW(type,text,WS_CHILD|WS_VISIBLE|style,x,y,w,h,window,
                             reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)),nullptr,nullptr);
    SendMessageW(child,WM_SETFONT,reinterpret_cast<WPARAM>(font),TRUE);
    return child;
}
void layoutControls() {
    RECT r=client();
    int w=r.right, h=r.bottom;
    MoveWindow(ports,w-322,19,114,250,TRUE);
    MoveWindow(refreshButton,w-198,18,90,36,TRUE);
    MoveWindow(connectButton,w-98,18,80,36,TRUE);
    int row=topBar+margin+speedRow(h-footer-topBar-margin);
    MoveWindow(slowerButton,w-margin-panelWidth+18,row,54,38,TRUE);
    MoveWindow(fasterButton,w-margin-72,row,54,38,TRUE);
    MoveWindow(homeButton,w-margin-panelWidth+18,h-footer-62,129,44,TRUE);
    MoveWindow(stopButton,w-margin-147,h-footer-62,129,44,TRUE);
    repaintMap();
}
LRESULT CALLBACK procedure(HWND hwnd,UINT msg,WPARAM wp,LPARAM lp) {
    switch(msg) {
    case WM_CREATE:
        window=hwnd;
        font=CreateFontW(-16,0,0,0,FW_NORMAL,FALSE,FALSE,FALSE,DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0,L"Microsoft YaHei UI");
        ports=control(L"COMBOBOX",L"",Ports,0,0,114,250,CBS_DROPDOWNLIST|WS_VSCROLL|CBS_SORT);
        SendMessageW(ports,CB_SETITEMHEIGHT,static_cast<WPARAM>(-1),29);
        refreshButton=control(L"BUTTON",L"刷新串口",Refresh,0,0,90,36,BS_OWNERDRAW);
        connectButton=control(L"BUTTON",L"连接",Connect,0,0,80,36,BS_OWNERDRAW);
        stopButton=control(L"BUTTON",L"停车",Stop,0,0,129,44,BS_OWNERDRAW);
        homeButton=control(L"BUTTON",L"回原点",Home,0,0,129,44,BS_OWNERDRAW);
        slowerButton=control(L"BUTTON",L"−",Slower,0,0,54,38,BS_OWNERDRAW);
        fasterButton=control(L"BUTTON",L"+",Faster,0,0,54,38,BS_OWNERDRAW);
        updateSpeedButtons();
        EnableWindow(stopButton,FALSE);
        EnableWindow(homeButton,FALSE);
        refreshPorts();
        layoutControls();
        return 0;
    case WM_SIZE:
        if (wp!=SIZE_MINIMIZED) layoutControls();
        return 0;
    case WM_DRAWITEM:
        drawButton(*reinterpret_cast<DRAWITEMSTRUCT*>(lp));
        return TRUE;
    case WM_ERASEBKGND: return 1;
    case WM_SETCURSOR:
        if (LOWORD(lp)==HTCLIENT && reinterpret_cast<HWND>(wp)==window && fresh()) {
            POINT cursor;
            GetCursorPos(&cursor);
            ScreenToClient(window,&cursor);
            RECT area=mapView().area;
            if (PtInRect(&area,cursor)) {
                SetCursor(LoadCursorW(nullptr,IDC_CROSS));
                return TRUE;
            }
        }
        break;
    case WM_GETMINMAXINFO:
        reinterpret_cast<MINMAXINFO*>(lp)->ptMinTrackSize={800,650}; return 0;
    case WM_PAINT: paint(); return 0;
    case WM_TIMER: pollPort(); return 0;
    case WM_MOUSEWHEEL: {
        POINT at{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
        ScreenToClient(window,&at);
        RECT map=mapView().area;
        if (!PtInRect(&map,at)) break;
        double minimum=havePose ? std::max(std::abs(car.position.x),std::abs(car.position.y)) : 0;
        if (GET_WHEEL_DELTA_WPARAM(wp)<0 && radius<8192) radius*=2;
        else if (GET_WHEEL_DELTA_WPARAM(wp)>0 && radius>2 && radius/2>=minimum) radius/=2;
        repaintMap();
        return 0;
    }
    case WM_LBUTTONDOWN: {
        POINT at{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)}; MapView m=mapView();
        if (PtInRect(&m.area,at)) sendTarget(m.world(at));
        return 0;
    }
    case WM_COMMAND:
        switch(LOWORD(wp)) {
        case Refresh: refreshPorts(); break;
        case Connect: if(connected()) disconnect(L"已断开",true); else openPort(); break;
        case Stop: if(sendCommand("STOP")) { haveTarget=false; command=L"已发送停车"; repaintMap(); updateStatus(); } break;
        case Home: sendTarget({0,0}); break;
        case Slower: adjustSpeed(-CRUISE_STEP_CMPS); break;
        case Faster: adjustSpeed(CRUISE_STEP_CMPS); break;
        }
        return 0;
    case WM_CLOSE: disconnect(L"",true); DestroyWindow(hwnd); return 0;
    case WM_DESTROY: DeleteObject(font); PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(hwnd,msg,wp,lp);
}
} // namespace

int WINAPI WinMain(HINSTANCE instance,HINSTANCE,LPSTR,int show) {
    WNDCLASSW wc{};
    wc.lpfnWndProc=procedure; wc.hInstance=instance; wc.lpszClassName=L"CarGroundStation";
    wc.hCursor=LoadCursorW(nullptr,IDC_ARROW);
    wc.hbrBackground=GetSysColorBrush(COLOR_BTNFACE);
    if (!RegisterClassW(&wc)) return 1;
    Gdiplus::GdiplusStartupInput startup;
    ULONG_PTR token;
    if (Gdiplus::GdiplusStartup(&token,&startup,nullptr)!=Gdiplus::Ok) return 1;
    HWND hwnd=CreateWindowW(wc.lpszClassName,L"小车地面站",WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN,
                            CW_USEDEFAULT,CW_USEDEFAULT,1080,740,nullptr,nullptr,instance,nullptr);
    if (!hwnd) return 1;
    ShowWindow(hwnd,show); UpdateWindow(hwnd);
    MSG msg{};
    while(GetMessageW(&msg,nullptr,0,0)>0) { TranslateMessage(&msg); DispatchMessageW(&msg); }
    Gdiplus::GdiplusShutdown(token);
    return static_cast<int>(msg.wParam);
}
