#include <windows.h>
#include <iostream>
#include <vector>
#include <cstring>
#include <list>
#include <cmath>
#include <stdbool.h>
#include <stdbool.h>
#include <stdbool.h>
#include <algorithm>
#include <cstdint>

float half = 0.5f;
struct BoolContainer {
    bool first;
    bool second;
};
// describes the dimension of the minor shapes in the greater object
struct SubBox { 
    float offset_x;
    float offset_y;
    float width;
    float height;
};
//describes the dimensions of the rectangle encompassing a 
//shape so it can be more efficiently determined if two objects are colliding
struct AABB { 
    float xmin;
    float xmax;
    float ymin;
    float ymax;
};

class rigidobject {
public:
    std::vector<float> center; // Center of mass: {x, y}
    bool is_static; //is the object something that moves like a ball?
                    // or is it something that doesn't like a wall?

    // Outer broad-phase half-extents.
    int box_width;
    int box_height;

    std::vector<float> nvec; // net force: {x, y}
    std::vector<float> velocity; // Combined velocity: {x, y}
    float mass; //mass of an object in kg
    float elasticity; // how well an object conserves it's velocity when it hits something 0.0-1.0
    std::string shape; //a string to be easy to debug what an object thinks it is
    //also serves as a reference for drawing the object

    // Local boxes relative to the object's center of mass.
    std::vector<SubBox> subboxes;
    //high ass robot needs to stop making everything a fucking constant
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
            static_cast<float>(center[0]),
            static_cast<float>(center[1])
        );
    }
};
std::vector<rigidobject> object_list;

void initialize(){// sets the initial conditions for a floor that does not move and a box that bounces
    object_list.push_back({
        {300, 300},
        false,
        50,
        50,
        {0, 0},
        {0, 0},
        250,
        1,
        "box",
        {
            {0, 0, 50, 50}
        }
    });
    object_list.push_back({
        {500, 300},
        false,
        50,
        50,
        {0, 0},
        {0, 0},
        250,
        1,
        "box",
        {
            {0, 0, 50, 50}
            
        }
    });
    object_list.push_back({
        {400, 300},
        true,
        400,
        300,
        {0, 0},
        {0, 0},
        0,
        0,
        "box",
        {
            {0.0f, -250.0f, 400.0f, 12.5f},  // Bottom wall (y: 0 to 25)
            {0.0f,  287.5f, 400.0f, 12.5f},  // Top wall    (y: 575 to 600)
            {-387.5f, 0.0f, 12.5f, 300.0f},  // Left wall   (x: 0 to 25)
            { 370.0f, 0.0f, 12.5f, 300.0f}   // Right wall  (x: 775 to 800)
        }
    });
}


//here goes the move 
//takes where an object currently is and returns where it should be
std::vector<float> move(rigidobject& obj, bool center) {
    float xnew = obj.center[0]; 
    float ynew = obj.center[1];
    if (!obj.is_static && obj.mass != 0.0f) {
        obj.nvec[1] -= 10.0 * obj.mass;
        obj.velocity[0] += (obj.nvec[0] / obj.mass);
        obj.velocity[1] += (obj.nvec[1] / obj.mass);
        xnew += obj.velocity[0];
        ynew += obj.velocity[1];
        obj.nvec[1] += 10.0 * obj.mass;
    }
    if (center){
        return {xnew,ynew};
    }
    else{
        return {
                xnew - obj.box_width,
                xnew + obj.box_width,
                ynew - obj.box_height,
                ynew + obj.box_height
            };
    }
}
//I swear I read the code enough to know what this does
uint32_t* draw() { // pretty self explanatory 
    uint32_t* finalframe = new uint32_t[800 * 600]();
    for (const rigidobject& obj : object_list) {
        for (const SubBox& subbox : obj.subboxes) {
            const int left =
                static_cast<int>(obj.center[0] + subbox.offset_x - subbox.width);
            const int right =
                static_cast<int>(obj.center[0] + subbox.offset_x + subbox.width);
            const int bottom =
                static_cast<int>(obj.center[1] + subbox.offset_y - subbox.height);
            const int top =
                static_cast<int>(obj.center[1] + subbox.offset_y + subbox.height);
            for (int y = bottom; y <= top; y++) {
                for (int x = left; x <= right; x++) {
                    // Do not write outside the framebuffer.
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
//creates the grid to manage processing
//essentially, the engine asks each object to go through the grid and ask which one it is
//then, it only compares the objects that are in the same grid
std::vector<std::vector<float>> create_grid(std::vector<rigidobject> object_list, int screen_width, int screen_height){
    std::vector<float> x_cuts;
    std::vector<float> y_cuts;
    int x = 1;
    int y = 1;
    int dividecount = -2;
    for (int i = 0; i < object_list.size(); i++){
        dividecount += 1;
    }
    bool dir = false;
    if (dividecount >= 1){
        for (int i = 0; i < dividecount; i++){
            if (dir){
                x += 1;
                dir = false;
            }
            else {
                y += 1;
                dir = true;
            }
        }
        screen_width /= x;
        screen_height /= y;
            for (int i = 1; i <= x; i++){
                x_cuts.push_back(screen_width * i);
            }
            for (int i = 1; i < y; i++){
                y_cuts.push_back(screen_height * i);
            }
        return {x_cuts,y_cuts};
    }
    else{
        return {{screen_width},{screen_height}};
    }
}


BoolContainer lesseroverlaps(const AABB& a, const AABB& b) {///my lazy ass is not rewriting this
    BoolContainer list = {(a.xmin < b.xmax && a.xmax > b.xmin), (a.ymin < b.ymax && a.ymax > b.ymin)};
    return list;
}

// Returns true if two subboxes actually collide, and outputs the push-out correction
bool subbox_collide(const AABB& a, const AABB& b, float& push_x, float& push_y) {
    BoolContainer overlap = lesseroverlaps(a, b);
    if (!overlap.first || !overlap.second) {
        return false; // Must overlap on BOTH axes at the same time!
    }

    float overlap_x = std::min(a.xmax, b.xmax) - std::max(a.xmin, b.xmin);
    float overlap_y = std::min(a.ymax, b.ymax) - std::max(a.ymin, b.ymin);

    push_x = 0.0f;
    push_y = 0.0f;

    if (overlap_x < overlap_y) {
        push_x = (a.xmin < b.xmin) ? -overlap_x : overlap_x;
    } else {
        push_y = (a.ymin < b.ymin) ? -overlap_y : overlap_y;
    }
    return true;
}

uint32_t* manage_objects() {
    rigidobject& room = object_list[object_list.size() - 1];

    for (int i = 0; i < object_list.size(); i++) {
        if (object_list[i].is_static) continue;

        object_list[i].center = move(object_list[i], true);

        for (const SubBox& abox : object_list[i].subboxes) {
            AABB abounds{
                object_list[i].center[0] + abox.offset_x - abox.width,
                object_list[i].center[0] + abox.offset_x + abox.width,
                object_list[i].center[1] + abox.offset_y - abox.height,
                object_list[i].center[1] + abox.offset_y + abox.height
            };

            for (const SubBox& bbox : room.subboxes) {
                AABB bbounds{
                    room.center[0] + bbox.offset_x - bbox.width,
                    room.center[0] + bbox.offset_x + bbox.width,
                    room.center[1] + bbox.offset_y - bbox.height,
                    room.center[1] + bbox.offset_y + bbox.height
                };

                float push_x = 0.0f, push_y = 0.0f;
                if (subbox_collide(abounds, bbounds, push_x, push_y)) {
                    object_list[i].center[0] += push_x;
                    object_list[i].center[1] += push_y;

                    if (push_x != 0.0f) object_list[i].velocity[0] *= -object_list[i].elasticity;
                    if (push_y != 0.0f) object_list[i].velocity[1] *= -object_list[i].elasticity;
                    std::cout << "hit\n";
                }
            }
        }
    }
    return draw();
}
//this is the big one
uint32_t* manage_obj(){
    std::vector<std::vector<float>> wants_2_go;
    //initial segment draws 
    for (int i = 0; i < object_list.size(); i++){
        wants_2_go.push_back(move(object_list[i], false));
        float speed_sq = object_list[i].velocity[1] * object_list[i].velocity[0] + object_list[i].velocity[1] * object_list[i].velocity[1];
        float threshold = std::min(object_list[i].box_width, object_list[i].box_height); // e.g., 50% of half-extent = 25% of total length
        if (speed_sq > threshold * threshold) {
            // Run swept-tunnel CCD
            std::vector<int> u = {object_list[i].velocity[0],object_list[i].velocity[0]};
        } 
        ///else {
            
        ///}
    };

    return draw();
}
//boilerplate to open a window I don't understand yet

LRESULT CALLBACK WindowProc(HWND hwnd, UINT uMsg, WPARAM wParam, LPARAM lParam) {
    switch (uMsg) {
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
    }
    return DefWindowProcA(hwnd, uMsg, wParam, lParam);
}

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
    bmi.bmiHeader.biHeight      = 600; // Negative = top-down (y=0 is the top row)
    bmi.bmiHeader.biPlanes      = 1;
    bmi.bmiHeader.biBitCount    = 32;      // 32 bits (4 bytes) per pixel
    bmi.bmiHeader.biCompression = BI_RGB;  // Uncompressed 0x00RRGGBB format
    std::vector<std::vector<float>> dividers = create_grid(object_list,bmi.bmiHeader.biWidth,bmi.bmiHeader.biHeight);
    while (running) {
        while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                running = false;
            }
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
        uint32_t* buffer = manage_objects();
        HDC device_context = GetDC(hwnd);
        StretchDIBits(
            device_context,
            0, 0, 800, 600, // Destination rectangle on the window
            0, 0, 800, 600, // Source rectangle from your buffer
            buffer,       // Pointer to your raw uint32_t pixels (use `buffer` if raw pointer)
            &bmi,                // The format description from Step 1
            DIB_RGB_COLORS,
            SRCCOPY              // Straight copy, no color blending
        );
        delete[] buffer;
        ReleaseDC(hwnd, device_context);
        // Physics and framebuffer rendering will go here
        Sleep(10);
        }
    return 0;
}
