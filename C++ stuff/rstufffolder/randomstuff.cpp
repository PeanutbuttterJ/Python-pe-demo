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



struct SubBox {
    float offset_x;
    float offset_y;
    float width;
    float height;
};

struct AABB {
    float xmin;
    float xmax;
    float ymin;
    float ymax;
};

class rigidobject {
public:
    std::vector<float> center; // Center of mass: {x, y}
    bool is_static;

    // Outer broad-phase half-extents.
    int box_width;
    int box_height;

    std::vector<float> nvec; // net force: {x, y}
    std::vector<float> velocity; // Combined velocity: {x, y}
    float mass;
    float elasticity;
    std::string shape;

    // Local boxes relative to the object's center of mass.
    std::vector<SubBox> subboxes;

    AABB outer_bounds(float x, float y) const {
        return {
            x - box_width,
            x + box_width,
            y - box_height,
            y + box_height
        };
    }

    AABB outer_bounds() const {
        return outer_bounds(
            static_cast<float>(center[0]),
            static_cast<float>(center[1])
        );
    }
};

std::vector<rigidobject> object_list;

void initialize(){
    object_list.push_back({
        {400, 300},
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
        {400, 549},
        true,
        400,
        50,
        {0, 0},
        {0, 0},
        0,
        0,
        "box",
        {
            {0, 0, 400, 50}
        }
    });
}

void resolve_collision(
    rigidobject& object_a,
    rigidobject& object_b,
    float normal_x,
    float normal_y,
    float penetration,
    float contact_x,
    float contact_y
){
    std::cout <<"whatever";
}


AABB world_subbox(
    const rigidobject& object,
    const SubBox& subbox,
    float object_x,
    float object_y
) {
    const float center_x = object_x + subbox.offset_x;
    const float center_y = object_y + subbox.offset_y;

    return {
        center_x - subbox.width,
        center_x + subbox.width,
        center_y - subbox.height,
        center_y + subbox.height
    };
}



std::vector<int> move(rigidobject obj) {// describes where an object is supposed to end up
    
    int xnew = obj.center[0];
    int ynew = obj.center[1];
    if (!obj.is_static && obj.mass != 0.0f) {
        obj.velocity[0] += static_cast<int>(obj.nvec[0] / obj.mass);
        obj.velocity[1] += static_cast<int>(obj.nvec[1] / obj.mass);
    }

    return {
        xnew - obj.box_width,
        xnew + obj.box_width,
        ynew - obj.box_height,
        ynew + obj.box_height
    };
}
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

uint32_t* manageobjects(std::vector<rigidobject>& objects) {
    // Store predicted object positions for this physics step.
    std::vector<std::vector<int>> predicted_centers;
    predicted_centers.reserve(objects.size());

    for (rigidobject& object : objects) {
        if (!object.is_static) {
            object.nvec[1] += 10.0f;
        }
        std::vector<int> predicted_edge = move(object);
        predicted_centers.push_back({
            (predicted_edge[0] + predicted_edge[1]) / 2,
            (predicted_edge[2] + predicted_edge[3]) / 2
        });
    }

    for (int i = 0; i < objects.size(); i++) {
        rigidobject& object_a = objects[i];

        const float ax = predicted_centers[i][0];
        const float ay = predicted_centers[i][1];
        const AABB outer_a = object_a.outer_bounds(ax, ay);

        for (int j = i + 1; j < objects.size(); j++) {
            rigidobject& object_b = objects[j];

            const float bx = predicted_centers[j][0];
            const float by = predicted_centers[j][1];
            const AABB outer_b = object_b.outer_bounds(bx, by);

            // Broad phase: reject objects whose outer bounds do not overlap.
            if (!overlaps(outer_a, outer_b)) {
                continue;
            }

            // Narrow phase: compare every local box against every other local box.
            for (const SubBox& subbox_a : object_a.subboxes) {
                const AABB world_a = world_subbox(
                    object_a, subbox_a, ax, ay
                );

                for (const SubBox& subbox_b : object_b.subboxes) {
                    const AABB world_b = world_subbox(
                        object_b, subbox_b, bx, by
                    );

                    if (!overlaps(world_a, world_b)) {
                        continue;
                    }

                    const float overlap_x =
                        std::min(world_a.xmax, world_b.xmax) -
                        std::max(world_a.xmin, world_b.xmin);

                    const float overlap_y =
                        std::min(world_a.ymax, world_b.ymax) -
                        std::max(world_a.ymin, world_b.ymin);

                    float normal_x = 0.0f;
                    float normal_y = 0.0f;
                    float penetration = 0.0f;

                    // Resolve along the axis with the least penetration.
                    if (overlap_x < overlap_y) {
                        penetration = overlap_x;
                        normal_x = (ax < bx) ? -1.0f : 1.0f;
                    } else {
                        penetration = overlap_y;
                        normal_y = (ay < by) ? -1.0f : 1.0f;
                    }

                    // Midpoint of the exact overlap rectangle.
                    const float contact_x =
                        (std::max(world_a.xmin, world_b.xmin) +
                         std::min(world_a.xmax, world_b.xmax)) * 0.5f;

                    const float contact_y =
                        (std::max(world_a.ymin, world_b.ymin) +
                         std::min(world_a.ymax, world_b.ymax)) * 0.5f;

                    resolve_collision(
                        object_a,
                        object_b,
                        normal_x,
                        normal_y,
                        penetration,
                        contact_x,
                        contact_y
                    );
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
    bmi.bmiHeader.biHeight      = -600; // Negative = top-down (y=0 is the top row)
    bmi.bmiHeader.biPlanes      = 1;
    bmi.bmiHeader.biBitCount    = 32;      // 32 bits (4 bytes) per pixel
    bmi.bmiHeader.biCompression = BI_RGB;  // Uncompressed 0x00RRGGBB format
    std::string mode;
    int framecount;
    std::cout << "(cont) or (disc)?";
    std::cin >> mode;

    if (mode != "disc"){
        while (running) {
            while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) {
                if (msg.message == WM_QUIT) {
                    running = false;
                }
                TranslateMessage(&msg);
                DispatchMessageA(&msg);
            }
            uint32_t* buffer = manageobjects(object_list);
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
            Sleep(1000);
        }
    }
    else {
        std::cout << "how many frames?";
        std::cin >> framecount;
        
        std::vector<uint32_t*> replay;
        for (int i = 0; i <= framecount;i++){
            replay.push_back(manageobjects(object_list));
        }
        for (int i = 0; i <= framecount;i++) {
            while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) {
                if (msg.message == WM_QUIT) {
                    running = false;
                }
                TranslateMessage(&msg);
                DispatchMessageA(&msg);
            }
            HDC device_context = GetDC(hwnd);
            StretchDIBits(
                device_context,
                0, 0, 800, 600, // Destination rectangle on the window
                0, 0, 800, 600, // Source rectangle from your buffer
                replay[i],       // Pointer to your raw uint32_t pixels (use `buffer` if raw pointer)
                &bmi,                // The format description from Step 1
                DIB_RGB_COLORS,
                SRCCOPY              // Straight copy, no color blending
            );
            Sleep(1000);
        }
    }
    return 0;
}
