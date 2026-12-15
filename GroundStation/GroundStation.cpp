#define _WIN32_WINNT 0x0601
#define UNICODE
#define _UNICODE
#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cwctype>
#include <sstream>
#include <string>
#include <vector>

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
        return {std::lround((area.left+area.right)*0.5 + p.x*scale()),
                std::lround((area.top+area.bottom)*0.5 - p.y*scale())};
    }
    Position world(POINT p) const {
        return {(p.x-(area.left+area.right)*0.5)/scale(), ((area.top+area.bottom)*0.5-p.y)/scale()};
    }
};

enum { Ports=101, Refresh, Connect, Stop, Home };
HWND window, ports, connectButton, stopButton, homeButton, values, status;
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
MapView mapView() {
    RECT r;
    GetClientRect(window, &r);
    r.top = 86;
    r.bottom = std::max(r.top, r.bottom-32);
    return {r, radius};
}
void repaintMap() {
    const RECT area = mapView().area;
    InvalidateRect(window, &area, FALSE);
}
void updateStatus() {
    bool ready = fresh();
    EnableWindow(homeButton, ready);
    std::wstring message = ready ? L"单击地图前往目标点    " + yawSource + command : L"等待有效回传，请检查蓝牙连接";
    SetWindowTextW(status, message.c_str());
}
void handleLine(const std::string& line) {
    if (line == "$YAW,GYRO" || line == "$YAW,ENCODER") {
        yawSource = line == "$YAW,GYRO" ? L"航向来源：陀螺仪    " : L"航向来源：轮编码器    ";
        return;
    }
    if (line == "$ACK,GOTO") {
        if (haveTarget) command = L"车端已接收目标";
        return;
    }
    if (!parsePose(line, car)) return;
    lastPose = GetTickCount64();
    havePose = true;
    Position p = car.position;
    if (trail.empty() || trail.back().x != p.x || trail.back().y != p.y) trail.push_back(p);
    if (trail.size() > 8000) trail.erase(trail.begin(), trail.begin()+1000);
    while (std::max(std::abs(p.x), std::abs(p.y)) > radius) radius *= 2;
    wchar_t buf[256];
    swprintf(buf, 256, L"估计位置 X %.3f m    Y %.3f m    航向 %.1f°    车速 %.2f m/s    左轮 %.2f m/s    右轮 %.2f m/s",
             p.x, p.y, car.yaw, car.speed, car.left, car.right);
    SetWindowTextW(values, buf);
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
    SetWindowTextW(status, reason.c_str());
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
        SetWindowTextW(status,L"请选择串口"); return;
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
            SetWindowTextW(values,L"等待里程计数据");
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
void sendTarget(Position p) {
    if (!fresh() || std::abs(p.x)>10000 || std::abs(p.y)>10000) return;
    char text[80];
    std::snprintf(text,sizeof(text),"GOTO,%.3f,%.3f",p.x,p.y);
    if (sendCommand(text)) {
        haveTarget = true; target = p;
        command = L"已发送目标，等待车端确认"; repaintMap(); updateStatus();
    }
}

void segment(HDC dc,int x,int y,int u,int v) {
    MoveToEx(dc,x,y,nullptr); LineTo(dc,u,v);
}
void label(HDC dc,int x,int y,const wchar_t* s) { TextOutW(dc,x,y,s,static_cast<int>(wcslen(s))); }
void drawMap(HDC dc,const MapView& m) {
    const RECT r=m.area; const POINT o=m.pixel({});
    SelectObject(dc,GetStockObject(DC_BRUSH));
    SelectObject(dc,GetStockObject(DC_PEN));
    SetDCBrushColor(dc,RGB(18,34,42));
    FillRect(dc,&r,(HBRUSH)GetStockObject(DC_BRUSH));
    SetDCPenColor(dc,RGB(45,65,72));
    double gap=m.scale()*m.radius/4;
    for (double x=fmod(o.x,gap); x<r.right; x+=gap) segment(dc,lround(x),r.top,lround(x),r.bottom);
    for (double y=r.top+fmod(o.y-r.top,gap); y<r.bottom; y+=gap) segment(dc,0,lround(y),r.right,lround(y));
    SetDCPenColor(dc,RGB(105,130,140));
    segment(dc,0,o.y,r.right,o.y); segment(dc,o.x,r.top,o.x,r.bottom);
    SelectObject(dc,font); SetBkMode(dc,TRANSPARENT); SetTextColor(dc,RGB(229,239,238));
    label(dc,r.right-34,o.y+3,L"+X"); label(dc,o.x+5,r.top+4,L"+Y");
    wchar_t scaleLabel[64]; swprintf(scaleLabel,64,L"每格 %g m",m.radius/4);
    label(dc,10,r.bottom-24,scaleLabel);
    SetDCPenColor(dc,RGB(52,211,188));
    if (trail.size()>1) {
        std::vector<POINT> path; path.reserve(trail.size());
        for (auto p:trail) path.push_back(m.pixel(p));
        Polyline(dc,path.data(),static_cast<int>(path.size()));
    }
    if (haveTarget) {
        POINT t=m.pixel(target);
        SetDCPenColor(dc,RGB(255,202,58));
        SelectObject(dc,GetStockObject(NULL_BRUSH));
        Ellipse(dc,t.x-7,t.y-7,t.x+8,t.y+8);
        segment(dc,t.x-10,t.y,t.x+10,t.y); segment(dc,t.x,t.y-10,t.x,t.y+10);
    }
    if (!havePose) return;
    label(dc,10,r.top+6,L"车速 (m/s)");
    SetDCPenColor(dc,RGB(160,178,180)); segment(dc,12,r.top+35,132,r.top+35);
    int tip=72+lround(std::clamp(car.speed,-0.6,0.6)*100);
    RECT bar{std::min(72,tip),r.top+32,std::max(72,tip),r.top+39};
    SelectObject(dc,GetStockObject(DC_BRUSH)); SetDCBrushColor(dc,RGB(110,243,205));
    FillRect(dc,&bar,(HBRUSH)GetStockObject(DC_BRUSH));
    segment(dc,72,r.top+29,72,r.top+42);
    label(dc,10,r.top+42,L"-0.6             +0.6");
    POINT p=m.pixel(car.position);
    double a=car.yaw*3.141592653589793/180;
    POINT arrow[]={{13,0},{-8,-7},{-4,0},{-8,7}};
    for (auto& pt:arrow) {
        auto x=pt.x, y=pt.y;
        pt={p.x+lround(x*cos(a)+y*sin(a)),p.y+lround(-x*sin(a)+y*cos(a))};
    }
    SetDCPenColor(dc,RGB(110,243,205)); Polygon(dc,arrow,4);
}
void paint() {
    PAINTSTRUCT ps; HDC front=BeginPaint(window,&ps);
    MapView m=mapView();
    int w=m.area.right, h=m.area.bottom-m.area.top;
    if (w>0 && h>0) {
        HDC back=CreateCompatibleDC(front);
        HBITMAP bitmap=CreateCompatibleBitmap(front,w,h);
        auto previous=SelectObject(back,bitmap);
        SetViewportOrgEx(back,0,-m.area.top,nullptr);
        drawMap(back,m);
        BitBlt(front,0,m.area.top,w,h,back,0,m.area.top,SRCCOPY);
        SelectObject(back,previous); DeleteObject(bitmap); DeleteDC(back);
    }
    EndPaint(window,&ps);
}
HWND control(const wchar_t* type,const wchar_t* text,int id,int x,int y,int w,int h,DWORD style=0) {
    HWND child=CreateWindowW(type,text,WS_CHILD|WS_VISIBLE|style,x,y,w,h,window,
                             reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)),nullptr,nullptr);
    SendMessageW(child,WM_SETFONT,reinterpret_cast<WPARAM>(font),TRUE);
    return child;
}
LRESULT CALLBACK procedure(HWND hwnd,UINT msg,WPARAM wp,LPARAM lp) {
    switch(msg) {
    case WM_CREATE:
        window=hwnd;
        font=CreateFontW(-16,0,0,0,FW_NORMAL,FALSE,FALSE,FALSE,DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0,L"Microsoft YaHei UI");
        ports=control(L"COMBOBOX",L"",Ports,10,9,100,250,CBS_DROPDOWNLIST|WS_VSCROLL|CBS_SORT);
        control(L"BUTTON",L"刷新串口",Refresh,118,8,92,30);
        connectButton=control(L"BUTTON",L"连接",Connect,218,8,72,30);
        stopButton=control(L"BUTTON",L"停车",Stop,298,8,72,30);
        homeButton=control(L"BUTTON",L"回原点",Home,378,8,80,30);
        values=control(L"STATIC",L"等待里程计数据",0,10,52,800,30);
        status=control(L"STATIC",L"请选择电脑端 CH340 的串口",0,10,540,800,26);
        EnableWindow(stopButton,FALSE); EnableWindow(homeButton,FALSE); refreshPorts(); return 0;
    case WM_SIZE:
        MoveWindow(values,10,52,LOWORD(lp)-20,30,TRUE);
        MoveWindow(status,10,HIWORD(lp)-27,LOWORD(lp)-20,25,TRUE);
        repaintMap(); return 0;
    case WM_GETMINMAXINFO:
        reinterpret_cast<MINMAXINFO*>(lp)->ptMinTrackSize={680,450}; return 0;
    case WM_PAINT: paint(); return 0;
    case WM_TIMER: pollPort(); return 0;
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
    HWND hwnd=CreateWindowW(wc.lpszClassName,L"小车地面站",WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN,
                            CW_USEDEFAULT,CW_USEDEFAULT,900,640,nullptr,nullptr,instance,nullptr);
    if (!hwnd) return 1;
    ShowWindow(hwnd,show); UpdateWindow(hwnd);
    MSG msg{};
    while(GetMessageW(&msg,nullptr,0,0)>0) { TranslateMessage(&msg); DispatchMessageW(&msg); }
    return static_cast<int>(msg.wParam);
}
