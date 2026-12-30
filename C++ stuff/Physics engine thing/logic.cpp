#define NOMINMAX
#include <windows.h>
#include <iostream>
#include <vector>
#include <cstring>
#include <list>
#include <cmath>
#include <stdbool.h>
#include <algorithm>
#include <cstdint>
#include <chrono>
#include <string>

float half = 0.5f;

/// This holds all the declarations

struct Vector2 {
    float zero;
    float one;
};

// Describes the dimensions of the minor shapes in the greater object
struct SubBox { 
    float offset_x;
    float offset_y;
    float width;
    float height;
};

// Describes the dimensions of the rectangle encompassing a shape
struct AABB { 
    float xmin;
    float xmax;
    float ymin;
    float ymax;
};

class rigidobject {
public:
    Vector2 center;      // Center of mass: {x, y}
    Vector2 prev_center;
    bool is_static;

    // Outer broad-phase half-extents.
    int box_width;
    int box_height;

    Vector2 nvec;        // Net force: {x, y}
    Vector2 velocity;    // Combined velocity: {x, y}
    float mass;          // Mass of an object in kg
    float elasticity;    // Restitution 0.0 - 1.0
    std::string shape;

    // Local boxes relative to the object's center of mass.
    std::vector<SubBox> subboxes;

    AABB outer_bounds(float x, float y) {
        return {
            x - box_width,
            x + box_width,
            y - box_height,
            y + box_height
        };
    }

    AABB outer_bounds() {
        return outer_bounds(
            static_cast<float>(center.zero),
            static_cast<float>(center.one)
        );
    }
};

std::vector<rigidobject> object_list;

void initialize() {
    object_list.push_back({
        {300.0f, 300.0f},
        {300.0f, 300.0f},
        false,
        50,
        50,
        {0.0f, 0.0f},
        {200.0f, 0.0f},
        250.0f,
        1.0f,
        "box",
        {
            {0.0f, 0.0f, 50.0f, 50.0f}
        }
    });
    object_list.push_back({
        {500.0f, 300.0f},
        {500.0f, 300.0f},
        false,
        50,
        50,
        {0.0f, 0.0f},
        {0.0f, 0.0f},
        250.0f,
        1.0f,
        "box",
        {
            {0.0f, 0.0f, 50.0f, 50.0f}
        }
    });
    object_list.push_back({
        {400.0f, 300.0f},
        {400.0f, 300.0f},
        true,
        400,
        300,
        {0.0f, 0.0f},
        {0.0f, 0.0f},
        0.0f,
        0.0f,
        "box",
        {
            {0.0f, -250.0f, 400.0f, 12.5f},  // Bottom wall (y: 0 to 25)
            {0.0f,  287.5f, 400.0f, 12.5f},  // Top wall    (y: 575 to 600)
            {-387.5f, 0.0f, 12.5f, 300.0f},  // Left wall   (x: 0 to 25)
            { 370.0f, 0.0f, 12.5f, 300.0f}   // Right wall  (x: 775 to 800)
        }
    });
}

// Integrates position & velocity and returns the new center as Vector2
Vector2 move_center(rigidobject& obj, float dt) {
    float xnew = obj.center.zero; 
    float ynew = obj.center.one;
    if (!obj.is_static && obj.mass != 0.0f) {
        obj.nvec.one -= 500.0f;
        float ay = obj.nvec.one;
        float ax = obj.nvec.zero; 
        xnew += (std::abs(obj.velocity.zero) >= 0.1f) ?  obj.velocity.zero * dt + 0.5f * ax * dt * dt : 0.0f;
        ynew += (std::abs(obj.velocity.one) >= 0.1f) ?  obj.velocity.one * dt + 0.5f * ay * dt * dt : 0.0f;
        obj.velocity.zero += ax * dt;
        obj.velocity.one += ay * dt;
    }
    return {xnew, ynew};
}

// Keeps your original signature for returning {xnew, ynew} or {xmin, xmax, ymin, ymax}
std::vector<float> move(rigidobject& obj, bool center, float dt) {
    Vector2 next = move_center(obj, dt);
    if (center) {
        return {next.zero, next.one};
    } else {
        return {
            next.zero - obj.box_width,
            next.zero + obj.box_width,
            next.one - obj.box_height,
            next.one + obj.box_height
        };
    }
}

uint32_t* draw() {
    uint32_t* finalframe = new uint32_t[800 * 600]();
    for (const rigidobject& obj : object_list) {
        for (const SubBox& subbox : obj.subboxes) {
            const int left =
                static_cast<int>(obj.center.zero + subbox.offset_x - subbox.width);
            const int right =
                static_cast<int>(obj.center.zero + subbox.offset_x + subbox.width);
            const int bottom =
                static_cast<int>(obj.center.one + subbox.offset_y - subbox.height);
            const int top =
                static_cast<int>(obj.center.one + subbox.offset_y + subbox.height);
            for (int y = bottom; y <= top; y++) {
                for (int x = left; x <= right; x++) {
                    if (x < 0 || x >= 800 || y < 0 || y >= 600) {
                        continue;
                    }
                    finalframe[y * 800 + x] = 0x00FFFFFF;
                }
            }
        }
    }
    return finalframe;
}

std::vector<std::vector<float>> create_grid(std::vector<rigidobject> object_list, float screen_width, float screen_height) {
    std::vector<float> x_cuts;
    std::vector<float> y_cuts;
    int x = 1;
    int y = 1;
    int dividecount = -2;
    for (int i = 0; i < object_list.size(); i++) {
        dividecount += 1;
    }
    bool dir = false;
    if (dividecount >= 1) {
        for (int i = 0; i < dividecount; i++) {
            if (dir) {
                x += 1;
                dir = false;
            } else {
                y += 1;
                dir = true;
            }
        }
        screen_width /= x;
        screen_height /= y;
        for (int i = 1; i <= x; i++) {
            x_cuts.push_back(screen_width * i);
        }
        for (int i = 1; i < y; i++) {
            y_cuts.push_back(screen_height * i);
        }
        return {x_cuts, y_cuts};
    } else {
        return {{screen_width}, {screen_height}};
    }
}

bool lesseroverlaps(const AABB& a, const AABB& b) {
    return a.xmin < b.xmax && a.xmax > b.xmin && a.ymin < b.ymax && a.ymax > b.ymin;
}

std::vector<float> DepthMeasure(const AABB& a, const AABB& b) {
    float overlap_x = std::min(a.xmax, b.xmax) - std::max(a.xmin, b.xmin);
    float overlap_y = std::min(a.ymax, b.ymax) - std::max(a.ymin, b.ymin);
    float push;
    float dir;
    if (overlap_x < overlap_y) {
        push = (a.xmin < b.xmin) ? -overlap_x : overlap_x;
        dir = 0.0f;
    } else {
        push = (a.ymin < b.ymin) ? -overlap_y : overlap_y;
        dir = 1.0f;
    }
    return {dir, push};
}

std::vector<std::vector<float>> greateroverlaps(rigidobject a, rigidobject b) {
    std::vector<std::vector<float>> collisions;
    float ASubBoxID = 0.0f;
    float BSubBoxID = 0.0f;
    std::vector<float> val;
    for (SubBox abox : a.subboxes) {
        AABB abounds{
            a.center.zero + abox.offset_x - abox.width,
            a.center.zero + abox.offset_x + abox.width,
            a.center.one + abox.offset_y - abox.height,
            a.center.one + abox.offset_y + abox.height,
        };
        for (SubBox bbox : b.subboxes) {
            AABB bbounds{
                b.center.zero + bbox.offset_x - bbox.width,
                b.center.zero + bbox.offset_x + bbox.width,
                b.center.one + bbox.offset_y - bbox.height,
                b.center.one + bbox.offset_y + bbox.height,
            };
            if (lesseroverlaps(abounds, bbounds)) {
                val = DepthMeasure(abounds, bbounds);
                collisions.push_back({ASubBoxID, BSubBoxID, val[0], val[1]});
            }
            BSubBoxID += 1.0f;
        }
        ASubBoxID += 1.0f;
    }
    return collisions;
}

uint32_t* manage_objects(float dt) {
    int timestep = 4;
    float CollisionRatio;
    Vector2 TotalSpeed;
    float depthcheck; 
    std::vector<std::vector<float>> collisions;
    for (int i = 0; i < object_list.size(); i++) {
        if (object_list[i].is_static) continue;
        else {
            object_list[i].center = move_center(object_list[i], dt);
            for (int t = i + 1; t < object_list.size(); t++){
                    collisions = greateroverlaps(object_list[i], object_list[t]);
                    if (collisions.size() > 0) {
                        TotalSpeed = {object_list[i].velocity.zero + object_list[t].velocity.zero,object_list[i].velocity.one + object_list[i].velocity.one};
                        CollisionRatio = 1 / (object_list[i].mass + object_list[t].mass);
                        for (int j = 0; j < collisions.size(); j++) {
                            if (collisions[j][2] == 1.0f) {
                                depthcheck = (object_list[i].center.one - object_list[i].prev_center.one);
                                object_list[i].velocity.one = -1.0f * object_list[i].elasticity * CollisionRatio * object_list[i].mass * TotalSpeed.one - (object_list[i].nvec.one * dt * (collisions[j][3]/ depthcheck));
                                object_list[i].center.one += collisions[j][3] * 0.5f;
                                if (!object_list[t].is_static){
                                    depthcheck = (object_list[t].center.one - object_list[t].prev_center.one);
                                    object_list[t].velocity.one = object_list[t].elasticity * CollisionRatio * object_list[t].mass * TotalSpeed.one - (object_list[t].nvec.one * dt * (collisions[j][3]/ depthcheck));
                                    object_list[t].center.one += collisions[j][3] * 0.5f;
                                }
                            } else if (collisions[j][2] == 0.0f){
                                depthcheck = (object_list[i].center.zero - object_list[i].prev_center.zero);
                                object_list[i].velocity.zero = -1.0f * object_list[i].elasticity * CollisionRatio * object_list[i].mass * TotalSpeed.zero - (object_list[i].nvec.zero * dt * (collisions[j][3]/depthcheck));
                                object_list[i].center.zero += collisions[j][3] * 0.5f;
                                if (!object_list[t].is_static){
                                    depthcheck = (object_list[t].center.zero - object_list[t].prev_center.zero);
                                    object_list[t].velocity.zero = object_list[t].elasticity * CollisionRatio * object_list[t].mass * TotalSpeed.zero - (object_list[t].nvec.zero * dt * (collisions[j][3]/depthcheck));
                                    object_list[t].center.zero += collisions[j][3] * 0.5f;
                                }
                            }
                            
                        }
                }
                object_list[i].prev_center = object_list[i].center;
            }

            object_list[i].nvec.one += 500.0f;
        }
    }
    return draw();
}



// Detects if something is in the way of a fast object
bool HSCollision(rigidobject object, Vector2 initial, Vector2 final) {
    return false;
}

// Experimental high-speed / swept collision manager
uint32_t* manage_obj(float dt) {
    std::vector<std::vector<float>> wants_2_go;
    for (int i = 0; i < object_list.size(); i++) {
        wants_2_go.push_back(move(object_list[i], false, dt));
        float speed_sq = object_list[i].velocity.zero * object_list[i].velocity.zero + object_list[i].velocity.one * object_list[i].velocity.one;
        float threshold = static_cast<float>(std::min(object_list[i].box_width, object_list[i].box_height));
        if (speed_sq > threshold * threshold) {
            // Run swept-tunnel CCD
            Vector2 u = {object_list[i].velocity.zero, object_list[i].velocity.one};
        } else {
            for (int k = 0; k < object_list.size(); k++) {
                if (object_list[k].is_static) continue;
                else {
                    object_list[k].center = move_center(object_list[k], dt);
                    std::vector<std::vector<float>> collisions = greateroverlaps(object_list[k], object_list[object_list.size() - 1]);
                    if (collisions.size() > 0) {
                        for (int j = 0; j < collisions.size(); j++) {
                            if (collisions[j][2] == 1.0f) {
                                object_list[k].center.one += collisions[j][3];
                                object_list[k].velocity.one *= -1.0f * object_list[k].elasticity;
                            } else {
                                object_list[k].center.zero += collisions[j][3];
                                object_list[k].velocity.zero *= -1.0f * object_list[k].elasticity;
                            }
                        }
                    }
                }
            }
        }
    }
    return draw();
}

LRESULT CALLBACK WindowProc(HWND hwnd, UINT uMsg, WPARAM wParam, LPARAM lParam) {
    switch (uMsg) {
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
    }
    return DefWindowProcA(hwnd, uMsg, wParam, lParam);
}

auto lastTime = std::chrono::high_resolution_clock::now();

int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE hPrevInstance, LPSTR lpCmdLine, int nCmdShow) {
    const char* CLASS_NAME = "EngineWindowClass";

    WNDCLASSA wc = {};
    wc.lpfnWndProc = WindowProc;
    wc.hInstance = hInstance;
    wc.lpszClassName = CLASS_NAME;
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    wc.hbrBackground = (HBRUSH)GetStockObject(BLACK_BRUSH);

    if (!RegisterClassA(&wc)) {
        return 0;
    }

    HWND hwnd = CreateWindowExA(
        0,
        CLASS_NAME,
        "From-Scratch Physics Engine",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT, CW_USEDEFAULT,
        800, 600,
        NULL,
        NULL,
        hInstance,
        NULL
    );

    if (hwnd == NULL) {
        return 0;
    }

    ShowWindow(hwnd, nCmdShow);
    MSG msg = {};
    bool running = true;
    initialize();
    BITMAPINFO bmi = {};
    bmi.bmiHeader.biSize        = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth       = 800;
    bmi.bmiHeader.biHeight      = 600;
    bmi.bmiHeader.biPlanes      = 1;
    bmi.bmiHeader.biBitCount    = 32;
    bmi.bmiHeader.biCompression = BI_RGB;
    std::vector<std::vector<float>> dividers = create_grid(object_list, bmi.bmiHeader.biWidth, bmi.bmiHeader.biHeight);
    while (running) {
        auto now = std::chrono::high_resolution_clock::now();
        float dt = std::chrono::duration<float>(now - lastTime).count();
        lastTime = now;
        if (dt > 0.05f) dt = 0.05f;
        while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                running = false;
            }
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
        uint32_t* buffer = manage_objects(dt);
        HDC device_context = GetDC(hwnd);
        StretchDIBits(
            device_context,
            0, 0, 800, 600,
            0, 0, 800, 600,
            buffer,
            &bmi,
            DIB_RGB_COLORS,
            SRCCOPY
        );
        delete[] buffer;
        ReleaseDC(hwnd, device_context);
        Sleep(16);
    }
    return 0;
}