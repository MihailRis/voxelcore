layout (location = 0) in vec3 a_position;
layout (location = 1) in vec4 a_color;
// other end of the line
layout (location = 2) in vec3 a_other;
// x: signed half width in pixels, yz: viewport size
layout (location = 3) in vec3 a_params;

out vec4 v_color;

uniform mat4 u_projview;

// clip the point to the near plane, so screen direction is defined
vec4 clip_near(vec4 point, vec4 other) {
    const float EPSILON = 1e-4;
    if (point.w >= EPSILON) {
        return point;
    }
    float t = (EPSILON - point.w) / (other.w - point.w);
    return mix(point, other, clamp(t, 0.0, 1.0));
}

void main(){
    v_color = a_color;
    vec4 pos = u_projview * vec4(a_position, 1.0);
    vec4 other = u_projview * vec4(a_other, 1.0);
    vec4 clippedPos = clip_near(pos, other);
    vec4 clippedOther = clip_near(other, pos);

    vec2 viewport = a_params.yz;
    vec2 screenPos = clippedPos.xy / clippedPos.w * viewport;
    vec2 screenOther = clippedOther.xy / clippedOther.w * viewport;
    vec2 dir = screenOther - screenPos;
    dir = length(dir) > 1e-6 ? normalize(dir) : vec2(1.0, 0.0);
    vec2 normal = vec2(-dir.y, dir.x);

    pos = clippedPos;
    pos.xy += normal * a_params.x * 2.0 / viewport * pos.w;
    gl_Position = pos;
}
