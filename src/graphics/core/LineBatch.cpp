#include "LineBatch.hpp"
#include "Mesh.hpp"

#include "graphics/backend/Device.hpp"

LineBatch::LineBatch(size_t capacity) : capacity(capacity) {

    buffer = std::make_unique<LineVertex[]>(capacity * 2);
    quads = std::make_unique<LineQuadVertex[]>(capacity * 3);
    mesh = std::make_unique<Mesh<LineQuadVertex>>(quads.get(), 0);
    index = 0;
}

LineBatch::~LineBatch(){
}

void LineBatch::line(
    float x1, float y1,
    float z1, float x2,
    float y2, float z2,
    float r, float g, float b, float a
) {
    if (index + 2 >= capacity) {
        flush();
    }
    buffer[index].position = {x1,y1,z1};
    buffer[index].color = {r,g,b,a};
    index++;

    buffer[index].position = {x2,y2,z2};
    buffer[index].color = {r,g,b,a};
    index++;
}

void LineBatch::box(float x, float y, float z, float w, float h, float d,
        float r, float g, float b, float a) {
    w *= 0.5f;
    h *= 0.5f;
    d *= 0.5f;

    line(x-w, y-h, z-d, x+w, y-h, z-d, r,g,b,a);
    line(x-w, y+h, z-d, x+w, y+h, z-d, r,g,b,a);
    line(x-w, y-h, z+d, x+w, y-h, z+d, r,g,b,a);
    line(x-w, y+h, z+d, x+w, y+h, z+d, r,g,b,a);

    line(x-w, y-h, z-d, x-w, y+h, z-d, r,g,b,a);
    line(x+w, y-h, z-d, x+w, y+h, z-d, r,g,b,a);
    line(x-w, y-h, z+d, x-w, y+h, z+d, r,g,b,a);
    line(x+w, y-h, z+d, x+w, y+h, z+d, r,g,b,a);

    line(x-w, y-h, z-d, x-w, y-h, z+d, r,g,b,a);
    line(x+w, y-h, z-d, x+w, y-h, z+d, r,g,b,a);
    line(x-w, y+h, z-d, x-w, y+h, z+d, r,g,b,a);
    line(x+w, y+h, z-d, x+w, y+h, z+d, r,g,b,a);
}

void LineBatch::flush(){
    if (index == 0)
        return;
    const auto& device = gfx::device();
    const float halfWidth = device.getLineWidth() * 0.5f;
    const glm::vec2 viewport = device.getViewport();
    size_t count = 0;
    for (size_t i = 0; i + 1 < index; i += 2) {
        const auto& a = buffer[i];
        const auto& b = buffer[i + 1];
        // two counter-clockwise triangles: (a-, b+, a+), (a-, b-, b+),
        // where sides are relative to the a->b screen direction normal
        const LineVertex* ends[] {&a, &b, &a, &a, &b, &b};
        const float sides[] {-1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f};
        for (int j = 0; j < 6; j++) {
            const auto& vertex = *ends[j];
            const auto& other = ends[j] == &a ? b : a;
            // the side is mirrored at the other end because direction is
            // computed from this end to the other one
            const float side = ends[j] == &a ? sides[j] : -sides[j];
            quads[count++] = LineQuadVertex {
                vertex.position,
                vertex.color,
                other.position,
                {side * halfWidth, viewport.x, viewport.y}};
        }
    }
    mesh->reload(quads.get(), count, true);
    mesh->draw(DrawPrimitive::triangle);
    index = 0;
}

void LineBatch::lineWidth(float width) {
    gfx::device().setLineWidth(width);
}
