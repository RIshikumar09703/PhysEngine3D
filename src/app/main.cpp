#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include "PhysicsEngine.h"
#include "CharacterController.h"
#include <vector>
#include <cmath>
#include <algorithm>
#include <random>

using namespace PhysMath;

const unsigned int WIDTH = 1024;
const unsigned int HEIGHT = 768;

// --- 3D Lit Shaders (Checkerboard Floor + Analytic Contact Shadows + Sphere Seams + Glass Walls) ---
const char* vertexShaderSrc = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;

uniform mat4 projection;
uniform mat4 view;
uniform mat4 model;

out vec3 FragPos;
out vec3 LocalPos;
out vec3 Normal;

void main() {
    LocalPos = aPos;
    vec4 worldPos = model * vec4(aPos, 1.0);
    FragPos = worldPos.xyz;
    Normal = mat3(transpose(inverse(model))) * aNormal;
    gl_Position = projection * view * worldPos;
}
)";

const char* fragmentShaderSrc = R"(
#version 330 core
out vec4 FragColor;

in vec3 FragPos;
in vec3 LocalPos;
in vec3 Normal;

uniform vec3 objectColor;
uniform vec3 lightDir;
uniform vec3 viewPos;
uniform int materialType; // 0 = rigid body, 1 = checkerboard floor, 2 = translucent wall, 3 = player capsule

uniform vec4 sphereData[32]; // xyz = pos, w = radius
uniform int sphereCount;

void main() {
    vec3 norm = normalize(Normal);
    vec3 lDir = normalize(-lightDir);
    vec3 baseColor = objectColor;

    if (materialType == 0) {
        float stripe = smoothstep(-0.08, 0.08, LocalPos.y) * 0.35 + 0.65;
        float seam = (abs(LocalPos.y) < 0.07 || abs(LocalPos.x) < 0.05) ? 0.52 : 1.0;
        baseColor *= stripe * seam;
    } else if (materialType == 1) {
        float cx = floor(FragPos.x);
        float cz = floor(FragPos.z);
        float checker = mod(cx + cz, 2.0);
        baseColor = mix(vec3(0.14, 0.16, 0.20), vec3(0.23, 0.26, 0.32), abs(checker));

        float shadow = 1.0;
        for (int i = 0; i < sphereCount; ++i) {
            vec3 sPos = sphereData[i].xyz;
            float r = sphereData[i].w;
            float distXZ = length(FragPos.xz - sPos.xz);
            float height = max(sPos.y - r, 0.0);
            float shadowRadius = r * (1.15 + height * 0.15);
            float strength = exp(-height * 0.45) * 0.68;
            float factor = smoothstep(shadowRadius * 0.25, shadowRadius, distXZ);
            shadow *= mix(1.0 - strength, 1.0, factor);
        }
        baseColor *= shadow;
    } else if (materialType == 3) {
        // Subtle visor/belt accent on player capsule
        if (LocalPos.z > 0.22 && abs(LocalPos.y - 0.52) < 0.12) {
            baseColor = vec3(0.95, 0.95, 1.0);
        }
    }

    vec3 ambient = 0.25 * baseColor;
    float diff = max(dot(norm, lDir), 0.0);
    vec3 diffuse = diff * baseColor;

    vec3 viewDir = normalize(viewPos - FragPos);
    vec3 halfDir = normalize(lDir + viewDir);
    float spec = pow(max(dot(norm, halfDir), 0.0), 32.0);
    vec3 specular = vec3(0.35) * spec;

    float alpha = (materialType == 2) ? 0.24 : 1.0;
    FragColor = vec4(ambient + diffuse + specular, alpha);
}
)";

// --- Unlit Line Shader for Debug Gizmos ---
const char* lineVertexShaderSrc = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aColor;
uniform mat4 projection;
uniform mat4 view;
out vec3 vColor;
void main() {
    vColor = aColor;
    gl_Position = projection * view * vec4(aPos, 1.0);
}
)";

const char* lineFragmentShaderSrc = R"(
#version 330 core
in vec3 vColor;
out vec4 FragColor;
void main() {
    FragColor = vec4(vColor, 1.0);
}
)";

struct Mesh {
    unsigned int VAO = 0;
    unsigned int VBO = 0;
    unsigned int EBO = 0;
    int indexCount = 0;
};

Mesh createUVSphere(int stacks, int sectors) {
    std::vector<float> vertices;
    std::vector<unsigned int> indices;

    for (int i = 0; i <= stacks; ++i) {
        float stackAngle = PI * 0.5f - i * (PI / stacks);
        float xy = std::cos(stackAngle);
        float y = std::sin(stackAngle);

        for (int j = 0; j <= sectors; ++j) {
            float sectorAngle = j * (2.0f * PI / sectors);
            float x = xy * std::cos(sectorAngle);
            float z = xy * std::sin(sectorAngle);

            vertices.push_back(x); vertices.push_back(y); vertices.push_back(z);
            vertices.push_back(x); vertices.push_back(y); vertices.push_back(z);
        }
    }

    for (int i = 0; i < stacks; ++i) {
        int k1 = i * (sectors + 1);
        int k2 = k1 + sectors + 1;

        for (int j = 0; j < sectors; ++j, ++k1, ++k2) {
            if (i != 0) {
                indices.push_back(k1);
                indices.push_back(k2);
                indices.push_back(k1 + 1);
            }
            if (i != (stacks - 1)) {
                indices.push_back(k1 + 1);
                indices.push_back(k2);
                indices.push_back(k2 + 1);
            }
        }
    }

    Mesh mesh;
    mesh.indexCount = static_cast<int>(indices.size());

    glGenVertexArrays(1, &mesh.VAO);
    glGenBuffers(1, &mesh.VBO);
    glGenBuffers(1, &mesh.EBO);

    glBindVertexArray(mesh.VAO);
    glBindBuffer(GL_ARRAY_BUFFER, mesh.VBO);
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), vertices.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mesh.EBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices.size() * sizeof(unsigned int), indices.data(), GL_STATIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);

    return mesh;
}

Mesh createFloorQuad(float halfSize) {
    float vertices[] = {
        -halfSize, 0.0f, -halfSize,  0.0f, 1.0f, 0.0f,
         halfSize, 0.0f, -halfSize,  0.0f, 1.0f, 0.0f,
         halfSize, 0.0f,  halfSize,  0.0f, 1.0f, 0.0f,
        -halfSize, 0.0f,  halfSize,  0.0f, 1.0f, 0.0f
    };
    unsigned int indices[] = {0, 2, 1, 0, 3, 2};

    Mesh mesh;
    mesh.indexCount = 6;

    glGenVertexArrays(1, &mesh.VAO);
    glGenBuffers(1, &mesh.VBO);
    glGenBuffers(1, &mesh.EBO);

    glBindVertexArray(mesh.VAO);
    glBindBuffer(GL_ARRAY_BUFFER, mesh.VBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mesh.EBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(indices), indices, GL_STATIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);

    return mesh;
}

Mesh createBoxMesh() {
    float vertices[] = {
        -0.5f, -0.5f, -0.5f,  0.0f,  0.0f, -1.0f,
         0.5f, -0.5f, -0.5f,  0.0f,  0.0f, -1.0f,
         0.5f,  0.5f, -0.5f,  0.0f,  0.0f, -1.0f,
        -0.5f,  0.5f, -0.5f,  0.0f,  0.0f, -1.0f,

        -0.5f, -0.5f,  0.5f,  0.0f,  0.0f,  1.0f,
         0.5f, -0.5f,  0.5f,  0.0f,  0.0f,  1.0f,
         0.5f,  0.5f,  0.5f,  0.0f,  0.0f,  1.0f,
        -0.5f,  0.5f,  0.5f,  0.0f,  0.0f,  1.0f,

        -0.5f, -0.5f, -0.5f, -1.0f,  0.0f,  0.0f,
        -0.5f,  0.5f, -0.5f, -1.0f,  0.0f,  0.0f,
        -0.5f,  0.5f,  0.5f, -1.0f,  0.0f,  0.0f,
        -0.5f, -0.5f,  0.5f, -1.0f,  0.0f,  0.0f,

         0.5f, -0.5f, -0.5f,  1.0f,  0.0f,  0.0f,
         0.5f,  0.5f, -0.5f,  1.0f,  0.0f,  0.0f,
         0.5f,  0.5f,  0.5f,  1.0f,  0.0f,  0.0f,
         0.5f, -0.5f,  0.5f,  1.0f,  0.0f,  0.0f,

        -0.5f, -0.5f, -0.5f,  0.0f, -1.0f,  0.0f,
         0.5f, -0.5f, -0.5f,  0.0f, -1.0f,  0.0f,
         0.5f, -0.5f,  0.5f,  0.0f, -1.0f,  0.0f,
        -0.5f, -0.5f,  0.5f,  0.0f, -1.0f,  0.0f,

        -0.5f,  0.5f, -0.5f,  0.0f,  1.0f,  0.0f,
         0.5f,  0.5f, -0.5f,  0.0f,  1.0f,  0.0f,
         0.5f,  0.5f,  0.5f,  0.0f,  1.0f,  0.0f,
        -0.5f,  0.5f,  0.5f,  0.0f,  1.0f,  0.0f
    };
    unsigned int indices[] = {
         0,  2,  1,  0,  3,  2,
         4,  5,  6,  4,  6,  7,
         8,  9, 10,  8, 10, 11,
        12, 14, 13, 12, 15, 14,
        16, 17, 18, 16, 18, 19,
        20, 22, 21, 20, 23, 22
    };

    Mesh mesh;
    mesh.indexCount = 36;

    glGenVertexArrays(1, &mesh.VAO);
    glGenBuffers(1, &mesh.VBO);
    glGenBuffers(1, &mesh.EBO);

    glBindVertexArray(mesh.VAO);
    glBindBuffer(GL_ARRAY_BUFFER, mesh.VBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mesh.EBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(indices), indices, GL_STATIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);

    return mesh;
}

Vec3 randomColor() {
    static std::mt19937 rng(42);
    static std::uniform_real_distribution<float> dist(0.35f, 0.95f);
    return {dist(rng), dist(rng), dist(rng)};
}

// ============================================================================
// 3D Raycasting, Mouse Spring-Grabbing & Debug Gizmo Batch Renderer
// ============================================================================
struct Ray {
    Vec3 origin;
    Vec3 direction;
};

Ray screenPointToRay(double mouseX, double mouseY, int width, int height, const Mat4& invVP) {
    float x = (2.0f * static_cast<float>(mouseX)) / static_cast<float>(width) - 1.0f;
    float y = 1.0f - (2.0f * static_cast<float>(mouseY)) / static_cast<float>(height);

    Vec4 nearWorld = invVP * Vec4(x, y, -1.0f, 1.0f);
    Vec4 farWorld  = invVP * Vec4(x, y,  1.0f, 1.0f);

    Vec3 nearPt = nearWorld.xyz() / nearWorld.w;
    Vec3 farPt  = farWorld.xyz()  / farWorld.w;

    return {nearPt, (farPt - nearPt).normalized()};
}

struct AppContext {
    PhysicsEngine* world = nullptr;
    CharacterController* player = nullptr;
    Mat4 invVP = Mat4::identity();
    int bodyIndex = -1;
    float distance = 0.0f;
    Vec3 localAnchor{0.0f, 0.0f, 0.0f};
    Vec3 currentTarget{0.0f, 0.0f, 0.0f};
    bool showGizmos = true;
    bool jumpQueued = false;
    bool thirdPersonCam = true;
};

struct DebugLineRenderer {
    unsigned int VAO = 0, VBO = 0, shader = 0;
    std::vector<float> vertices;

    void init() {
        unsigned int vs = glCreateShader(GL_VERTEX_SHADER);
        glShaderSource(vs, 1, &lineVertexShaderSrc, nullptr);
        glCompileShader(vs);

        unsigned int fs = glCreateShader(GL_FRAGMENT_SHADER);
        glShaderSource(fs, 1, &lineFragmentShaderSrc, nullptr);
        glCompileShader(fs);

        shader = glCreateProgram();
        glAttachShader(shader, vs);
        glAttachShader(shader, fs);
        glLinkProgram(shader);
        glDeleteShader(vs);
        glDeleteShader(fs);

        glGenVertexArrays(1, &VAO);
        glGenBuffers(1, &VBO);
        glBindVertexArray(VAO);
        glBindBuffer(GL_ARRAY_BUFFER, VBO);
        glBufferData(GL_ARRAY_BUFFER, 65536 * sizeof(float), nullptr, GL_DYNAMIC_DRAW);

        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
        glEnableVertexAttribArray(1);
    }

    void addLine(const Vec3& a, const Vec3& b, const Vec3& color) {
        vertices.insert(vertices.end(), {a.x, a.y, a.z, color.x, color.y, color.z});
        vertices.insert(vertices.end(), {b.x, b.y, b.z, color.x, color.y, color.z});
    }

    void flush(const Mat4& projection, const Mat4& view) {
        if (vertices.empty()) return;

        glDisable(GL_DEPTH_TEST);
        glUseProgram(shader);
        glUniformMatrix4fv(glGetUniformLocation(shader, "projection"), 1, GL_FALSE, projection.data());
        glUniformMatrix4fv(glGetUniformLocation(shader, "view"), 1, GL_FALSE, view.data());

        glBindVertexArray(VAO);
        glBindBuffer(GL_ARRAY_BUFFER, VBO);
        glBufferSubData(GL_ARRAY_BUFFER, 0, vertices.size() * sizeof(float), vertices.data());
        glDrawArrays(GL_LINES, 0, static_cast<int>(vertices.size() / 6));

        glEnable(GL_DEPTH_TEST);
        vertices.clear();
    }
};

void mouseButtonCallback(GLFWwindow* window, int button, int action, int mods) {
    (void)mods;
    if (button != GLFW_MOUSE_BUTTON_LEFT)
     return;
    auto* ctx = static_cast<AppContext*>(glfwGetWindowUserPointer(window));

    if (action == GLFW_PRESS) {
        double mx, my;
        int winW, winH;
        glfwGetCursorPos(window, &mx, &my);
        glfwGetWindowSize(window, &winW, &winH);

        Ray ray = screenPointToRay(mx, my, winW, winH, ctx->invVP);
        RaycastHit hit = ctx->world->raycast(ray.origin, ray.direction, true);

        if (hit.bodyIndex != -1) {
            ctx->bodyIndex = hit.bodyIndex;
            ctx->distance = hit.distance;
            ctx->currentTarget = hit.point;

            const RigidBody& b = ctx->world->getBody(hit.bodyIndex);
            Mat3 RT = Mat3::fromQuat(b.orientation).transposed();
            ctx->localAnchor = RT * (hit.point - b.position);
        }
    } else if (action == GLFW_RELEASE) {
        ctx->bodyIndex = -1;
    }
}

void keyCallback(GLFWwindow* window, int key, int scancode, int action, int mods) {
    (void)scancode;
    (void)mods;
    if (action != GLFW_PRESS) return;
    auto* ctx = static_cast<AppContext*>(glfwGetWindowUserPointer(window));

    if (key == GLFW_KEY_F) {
        ctx->jumpQueued = true;
    } else if (key == GLFW_KEY_TAB) {
        ctx->thirdPersonCam = !ctx->thirdPersonCam;
    } else if (key == GLFW_KEY_SPACE) {
        static std::mt19937 rng(1337);
        static std::uniform_real_distribution<float> xzDist(-3.5f, 3.5f);
        static std::uniform_real_distribution<float> velDist(-3.0f, 3.0f);

        for (int i = 0; i < 4; ++i) {
            Vec3 pos{xzDist(rng), 5.5f + i * 1.2f, xzDist(rng)};
            Vec3 vel{velDist(rng), 0.0f, velDist(rng)};
            if (i % 2 == 0) {
                ctx->world->addBody(RigidBody::createSphere(pos, vel, 0.45f, 1.0f, 0.85f, randomColor()));
            } else {
                RigidBody box = RigidBody::createBox(pos, vel, {0.42f, 0.35f, 0.42f}, 1.5f, 0.45f, randomColor());
                box.orientation = Quat::fromAxisAngle({1.0f, 0.5f, 0.2f}, radians(25.0f * i));
                ctx->world->addBody(box);
            }
        }
    } else if (key == GLFW_KEY_C) {
        ctx->bodyIndex = -1;
        ctx->world->clearDynamicBodies();
    } else if (key == GLFW_KEY_G) {
        ctx->showGizmos = !ctx->showGizmos;
    }
}

int main() {
    glfwInit();
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* window = glfwCreateWindow(WIDTH, HEIGHT, "Custom PhysMath 3D Physics & RPG Engine", nullptr, nullptr);
    glfwMakeContextCurrent(window);
    gladLoadGLLoader((GLADloadproc)glfwGetProcAddress);

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    unsigned int vs = glCreateShader(GL_VERTEX_SHADER);
    glShaderSource(vs, 1, &vertexShaderSrc, nullptr);
    glCompileShader(vs);

    unsigned int fs = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(fs, 1, &fragmentShaderSrc, nullptr);
    glCompileShader(fs);

    unsigned int shaderProgram = glCreateProgram();
    glAttachShader(shaderProgram, vs);
    glAttachShader(shaderProgram, fs);
    glLinkProgram(shaderProgram);
    glDeleteShader(vs);
    glDeleteShader(fs);

    DebugLineRenderer gizmos;
    gizmos.init();

    Mesh sphereMesh = createUVSphere(24, 36);
    Mesh floorMesh  = createFloorQuad(6.0f);
    Mesh boxMesh    = createBoxMesh();

    PhysicsEngine world;
    // Static obstacles (including jumpable stepping platforms)
    world.addBody(RigidBody::createSphere({-2.2f, 0.8f, -1.0f}, {0.0f, 0.0f, 0.0f}, 0.8f, 0.0f, 0.90f, {0.50f, 0.55f, 0.62f}));
    world.addBody(RigidBody::createBox({    2.0f, 0.45f, -0.5f}, {0.0f, 0.0f, 0.0f}, {0.85f, 0.45f, 0.85f}, 0.0f, 0.80f, {0.45f, 0.52f, 0.60f}));
    world.addBody(RigidBody::createBox({    2.0f, 0.95f, -2.3f}, {0.0f, 0.0f, 0.0f}, {0.85f, 0.95f, 0.85f}, 0.0f, 0.80f, {0.40f, 0.47f, 0.56f}));

    // Dynamic 3D spheres
    world.addBody(RigidBody::createSphere({-1.5f, 5.5f,  0.2f}, { 2.2f, 0.0f, -1.5f}, 0.50f, 1.0f, 0.85f, {0.95f, 0.35f, 0.35f}));
    world.addBody(RigidBody::createSphere({ 0.1f, 7.5f, -1.5f}, { 1.4f, 0.0f,  2.2f}, 0.45f, 0.8f, 0.90f, {0.95f, 0.80f, 0.25f}));

    // Dynamic tilted 3D boxes (OBBs)
    RigidBody crate1 = RigidBody::createBox({0.2f, 5.8f, 0.6f}, {-1.2f, 0.0f, 0.4f}, {0.45f, 0.40f, 0.45f}, 2.0f, 0.45f, {0.85f, 0.55f, 0.25f});
    crate1.orientation = Quat::fromAxisAngle({1.0f, 0.4f, 0.3f}, radians(28.0f));
    world.addBody(crate1);

    CharacterController player;
    player.position = {0.0f, 0.0f, 3.6f};

    float camYaw = 0.0f;
    float camPitch = radians(24.0f);
    float camDist = 6.5f;

    Vec3 camPos{0.0f, 7.5f, 14.5f};
    Vec3 camTarget{0.0f, 1.2f, 0.0f};
    Vec3 lightDir{-0.4f, -1.0f, -0.3f};

    Mat4 projection = Mat4::perspective(radians(45.0f), (float)WIDTH / HEIGHT, 0.1f, 100.0f);
    Mat4 view = Mat4::lookAt(camPos, camTarget, {0.0f, 1.0f, 0.0f});

    AppContext appCtx;
    appCtx.world = &world;
    appCtx.player = &player;
    appCtx.invVP = (projection * view).inverse();

    glfwSetWindowUserPointer(window, &appCtx);
    glfwSetKeyCallback(window, keyCallback);
    glfwSetMouseButtonCallback(window, mouseButtonCallback);

    const float fixedDt = 1.0f / 120.0f;
    float accumulator = 0.0f;
    float lastTime = (float)glfwGetTime();

    while (!glfwWindowShouldClose(window)) {
        float currentTime = (float)glfwGetTime();
        float frameTime = std::min(currentTime - lastTime, 0.05f);
        lastTime = currentTime;
        accumulator += frameTime;

        // Orbit Camera Yaw / Pitch Controls (Q/E or Arrow Keys)
        if (glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_Q) == GLFW_PRESS) {
            camYaw += 1.8f * frameTime;
        }
        if (glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_E) == GLFW_PRESS) {
            camYaw -= 1.8f * frameTime;
        }
        if (glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS) {
            camPitch = std::min(radians(70.0f), camPitch + 1.2f * frameTime);
        }
        if (glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS) {
            camPitch = std::max(radians(8.0f), camPitch - 1.2f * frameTime);
        }

        // Camera-relative WASD input on XZ plane
        Vec3 camForward{-std::sin(camYaw), 0.0f, -std::cos(camYaw)};
        Vec3 camRight{std::cos(camYaw), 0.0f, -std::sin(camYaw)};
        Vec3 wishDir{0.0f, 0.0f, 0.0f};
        if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS) wishDir += camForward;
        if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS) wishDir -= camForward;
        if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS) wishDir += camRight;
        if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS) wishDir -= camRight;
        if (wishDir.lengthSq() > EPSILON) wishDir = wishDir.normalized();

        // Update Camera (Third-Person Spring-Arm vs. Arena Overview)
        if (appCtx.thirdPersonCam) {
            camTarget = player.getCenter() + Vec3(0.0f, 0.25f, 0.0f);
            Vec3 offset{
                std::sin(camYaw) * std::cos(camPitch) * camDist,
                std::sin(camPitch) * camDist,
                std::cos(camYaw) * std::cos(camPitch) * camDist
            };
            camPos = camTarget + offset;
            // Clamp camera inside outer bounds so glass walls don't obscure player
            camPos.x = std::max(-8.5f, std::min(8.5f, camPos.x));
            camPos.z = std::max(-8.5f, std::min(8.5f, camPos.z));
            camPos.y = std::max(0.6f, camPos.y);
        } else {
            camTarget = {0.0f, 1.2f, 0.0f};
            camPos = {std::sin(camYaw) * 14.5f, 7.5f, std::cos(camYaw) * 14.5f};
        }
        view = Mat4::lookAt(camPos, camTarget, {0.0f, 1.0f, 0.0f});
        appCtx.invVP = (projection * view).inverse();

        // Update spring target from current cursor ray while holding Left Mouse Button
        if (appCtx.bodyIndex >= 0 && appCtx.bodyIndex < world.getBodyCount()) {
            double mx, my;
            int winW, winH;
            glfwGetCursorPos(window, &mx, &my);
            glfwGetWindowSize(window, &winW, &winH);
            Ray ray = screenPointToRay(mx, my, winW, winH, appCtx.invVP);
            appCtx.currentTarget = ray.origin + ray.direction * appCtx.distance;
        }

        while (accumulator >= fixedDt) {
            if (appCtx.bodyIndex >= 0 && appCtx.bodyIndex < world.getBodyCount()) {
                RigidBody& b = world.getBody(appCtx.bodyIndex);
                Mat3 R = Mat3::fromQuat(b.orientation);
                Vec3 worldAnchor = b.position + (R * appCtx.localAnchor);
                Vec3 anchorVel = b.velocity + cross(b.angularVelocity, worldAnchor - b.position);

                Vec3 stretch = appCtx.currentTarget - worldAnchor;
                float stiffness = 95.0f;
                float damping = 12.0f;
                Vec3 springForce = stretch * stiffness - anchorVel * damping;
                b.applyImpulseAtPoint(springForce * fixedDt, worldAnchor - b.position);
            }

            player.update(fixedDt, wishDir, appCtx.jumpQueued, world);
            appCtx.jumpQueued = false;

            world.step(fixedDt);
            accumulator -= fixedDt;
        }

        glClearColor(0.08f, 0.09f, 0.12f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glUseProgram(shaderProgram);
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "projection"), 1, GL_FALSE, projection.data());
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "view"), 1, GL_FALSE, view.data());
        glUniform3f(glGetUniformLocation(shaderProgram, "lightDir"), lightDir.x, lightDir.y, lightDir.z);
        glUniform3f(glGetUniformLocation(shaderProgram, "viewPos"), camPos.x, camPos.y, camPos.z);

        const auto& bodies = world.getBodies();
        int count = std::min(static_cast<int>(bodies.size()) + 1, 32);
        std::vector<float> sData(count * 4);
        // Include player shadow at slot 0
        sData[0] = player.position.x;
        sData[1] = player.position.y + player.radius;
        sData[2] = player.position.z;
        sData[3] = player.radius * 1.15f;

        for (int i = 0; i < count - 1; ++i) {
            sData[(i + 1) * 4 + 0] = bodies[i].position.x;
            sData[(i + 1) * 4 + 1] = bodies[i].position.y;
            sData[(i + 1) * 4 + 2] = bodies[i].position.z;
            sData[(i + 1) * 4 + 3] = (bodies[i].shape == ShapeType::Sphere)
                ? bodies[i].radius
                : std::max(bodies[i].halfExtents.x, bodies[i].halfExtents.z);
        }
        glUniform1i(glGetUniformLocation(shaderProgram, "sphereCount"), count);
        glUniform4fv(glGetUniformLocation(shaderProgram, "sphereData"), count, sData.data());

        // 1. Draw Checkerboard Floor with Contact Shadows
        glUniform1i(glGetUniformLocation(shaderProgram, "materialType"), 1);
        Mat4 floorModel = Mat4::identity();
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, floorModel.data());
        glUniform3f(glGetUniformLocation(shaderProgram, "objectColor"), 0.20f, 0.22f, 0.28f);
        glBindVertexArray(floorMesh.VAO);
        glDrawElements(GL_TRIANGLES, floorMesh.indexCount, GL_UNSIGNED_INT, 0);

        // 2. Draw all 3D Spheres & 3D Oriented Boxes
        glUniform1i(glGetUniformLocation(shaderProgram, "materialType"), 0);
        for (const auto& b : bodies) {
            if (b.shape == ShapeType::Sphere) {
                glBindVertexArray(sphereMesh.VAO);
                Mat4 model = Mat4::translate(b.position)
                           * Mat4::fromQuat(b.orientation)
                           * Mat4::scale(Vec3(b.radius));
                glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, model.data());
                glUniform3f(glGetUniformLocation(shaderProgram, "objectColor"), b.color.x, b.color.y, b.color.z);
                glDrawElements(GL_TRIANGLES, sphereMesh.indexCount, GL_UNSIGNED_INT, 0);
            } else {
                glBindVertexArray(boxMesh.VAO);
                Mat4 model = Mat4::translate(b.position)
                           * Mat4::fromQuat(b.orientation)
                           * Mat4::scale(b.halfExtents * 2.0f);
                glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, model.data());
                glUniform3f(glGetUniformLocation(shaderProgram, "objectColor"), b.color.x, b.color.y, b.color.z);
                glDrawElements(GL_TRIANGLES, boxMesh.indexCount, GL_UNSIGNED_INT, 0);
            }
        }

        // 3. Draw Player Capsule (Bottom Hemisphere + Torso + Top Hemisphere + Facing Visor)
        glUniform1i(glGetUniformLocation(shaderProgram, "materialType"), 3);
        glUniform3f(glGetUniformLocation(shaderProgram, "objectColor"), 0.22f, 0.65f, 0.95f);
        Mat4 playerRot = Mat4::fromQuat(Quat::fromAxisAngle({0.0f, 1.0f, 0.0f}, player.facingYaw));

        glBindVertexArray(sphereMesh.VAO);
        Mat4 botCap = Mat4::translate(player.getSegmentBottom()) * playerRot * Mat4::scale(Vec3(player.radius));
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, botCap.data());
        glDrawElements(GL_TRIANGLES, sphereMesh.indexCount, GL_UNSIGNED_INT, 0);

        Mat4 topCap = Mat4::translate(player.getSegmentTop()) * playerRot * Mat4::scale(Vec3(player.radius));
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, topCap.data());
        glDrawElements(GL_TRIANGLES, sphereMesh.indexCount, GL_UNSIGNED_INT, 0);

        glBindVertexArray(boxMesh.VAO);
        float torsoH = player.height - 2.0f * player.radius;
        Mat4 torso = Mat4::translate(player.getCenter()) * playerRot * Mat4::scale({player.radius * 1.55f, torsoH, player.radius * 1.55f});
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, torso.data());
        glDrawElements(GL_TRIANGLES, boxMesh.indexCount, GL_UNSIGNED_INT, 0);

        // Visor block showing forward facing direction
        glUniform3f(glGetUniformLocation(shaderProgram, "objectColor"), 0.95f, 0.95f, 1.0f);
        Vec3 forwardVec{std::sin(player.facingYaw), 0.0f, std::cos(player.facingYaw)};
        Mat4 visor = Mat4::translate(player.getSegmentTop() + forwardVec * (player.radius * 0.85f))
                   * playerRot
                   * Mat4::scale({player.radius * 1.1f, 0.14f, 0.22f});
        glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, visor.data());
        glDrawElements(GL_TRIANGLES, boxMesh.indexCount, GL_UNSIGNED_INT, 0);

        // 4. Draw Translucent Glass Arena Perimeter Walls
        glDepthMask(GL_FALSE);
        glUniform1i(glGetUniformLocation(shaderProgram, "materialType"), 2);
        glUniform3f(glGetUniformLocation(shaderProgram, "objectColor"), 0.45f, 0.72f, 0.95f);
        glBindVertexArray(boxMesh.VAO);

        const float wallH = 1.6f;
        const float wallT = 0.12f;
        Mat4 walls[4] = {
            Mat4::translate({ 0.0f, wallH * 0.5f, -6.06f}) * Mat4::scale({12.24f, wallH, wallT}),
            Mat4::translate({ 0.0f, wallH * 0.5f,  6.06f}) * Mat4::scale({12.24f, wallH, wallT}),
            Mat4::translate({-6.06f, wallH * 0.5f,  0.0f}) * Mat4::scale({wallT, wallH, 12.0f}),
            Mat4::translate({ 6.06f, wallH * 0.5f,  0.0f}) * Mat4::scale({wallT, wallH, 12.0f})
        };
        for (const auto& wModel : walls) {
            glUniformMatrix4fv(glGetUniformLocation(shaderProgram, "model"), 1, GL_FALSE, wModel.data());
            glDrawElements(GL_TRIANGLES, boxMesh.indexCount, GL_UNSIGNED_INT, 0);
        }
        glDepthMask(GL_TRUE);

        // 5. Render Debug Gizmos
        if (appCtx.showGizmos) {
            // Player capsule spine & facing ray
            gizmos.addLine(player.getSegmentBottom(), player.getSegmentTop(), {0.1f, 1.0f, 0.9f});
            gizmos.addLine(player.getCenter(), player.getCenter() + forwardVec * 0.9f, {1.0f, 1.0f, 1.0f});

            for (const auto& b : bodies) {
                Mat3 R = Mat3::fromQuat(b.orientation);
                float axisLen = (b.shape == ShapeType::Sphere) ? b.radius * 1.4f : 0.9f;
                gizmos.addLine(b.position, b.position + R.col(0) * axisLen, {1.0f, 0.2f, 0.2f});
                gizmos.addLine(b.position, b.position + R.col(1) * axisLen, {0.2f, 1.0f, 0.2f});
                gizmos.addLine(b.position, b.position + R.col(2) * axisLen, {0.2f, 0.5f, 1.0f});

                if (b.invMass > 0.0f && b.velocity.lengthSq() > 0.05f) {
                    gizmos.addLine(b.position, b.position + b.velocity * 0.25f, {1.0f, 0.9f, 0.1f});
                }
            }
            for (const auto& c : world.getDebugContacts()) {
                gizmos.addLine(c.point, c.point + c.normal * 0.65f, {1.0f, 0.2f, 0.9f});
            }
            if (appCtx.bodyIndex >= 0 && appCtx.bodyIndex < world.getBodyCount()) {
                const RigidBody& b = world.getBody(appCtx.bodyIndex);
                Vec3 worldAnchor = b.position + Mat3::fromQuat(b.orientation) * appCtx.localAnchor;
                gizmos.addLine(worldAnchor, appCtx.currentTarget, {0.1f, 0.95f, 1.0f});
            }
            gizmos.flush(projection, view);
        }

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    glfwTerminate();
    return 0;
}