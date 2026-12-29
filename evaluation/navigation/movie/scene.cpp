// Render the frozen field and articulated robot into a private OpenGL
// framebuffer. The caller owns the QGuiApplication. No connection to Gazebo or
// navigation.
#define GL_GLEXT_PROTOTYPES
#include <QMatrix4x4>
#include <QOffscreenSurface>
#include <QOpenGLContext>
#include <QOpenGLFramebufferObject>
#include <QOpenGLShaderProgram>
#include <QVector3D>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <vector>
using V = QVector3D;
using Matrix = QMatrix4x4;
struct Triangle {
  V a, b, c, color;
};
struct Vertex {
  V point, normal, color;
};
struct Mesh {
  GLuint buffer = 0;
  GLsizei count = 0;
  void upload(const std::vector<Triangle> &faces) {
    std::vector<Vertex> data;
    data.reserve(faces.size() * 3);
    for (auto &t : faces) {
      auto n = V::normal(t.a, t.b, t.c);
      for (auto p : {t.a, t.b, t.c})
        data.push_back({p, n, t.color});
    }
    count = data.size();
    glGenBuffers(1, &buffer);
    glBindBuffer(GL_ARRAY_BUFFER, buffer);
    glBufferData(GL_ARRAY_BUFFER, data.size() * sizeof(Vertex), data.data(),
                 GL_STATIC_DRAW);
  }
  void draw() const {
    glBindBuffer(GL_ARRAY_BUFFER, buffer);
    for (int i = 0; i < 3; i++) {
      glEnableVertexAttribArray(i);
      glVertexAttribPointer(i, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                            (void *)(i * sizeof(V)));
    }
    glDrawArrays(GL_TRIANGLES, 0, count);
  }
};
struct Studio {
  QOffscreenSurface surface;
  QOpenGLContext gl;
  QOpenGLShaderProgram shader;
  QOpenGLFramebufferObject *frame = nullptr, *copy = nullptr;
  Mesh field, base, turret, head;
  int w, h;
  void init(int width, int height, const std::string &folder, const char *geo) {
    w = width;
    h = height;
    surface.create();
    if (!gl.create() || !gl.makeCurrent(&surface))
      throw std::runtime_error("OpenGL context failed");
    std::cerr << glGetString(GL_RENDERER) << std::endl;
    QOpenGLFramebufferObjectFormat fmt;
    fmt.setSamples(4);
    fmt.setAttachment(QOpenGLFramebufferObject::Depth);
    frame = new QOpenGLFramebufferObject(w, h, fmt);
    copy = new QOpenGLFramebufferObject(w, h);
    if (!copy->isValid() || !frame->isValid())
      throw std::runtime_error("Framebuffer unavailable");
    std::ifstream src(geo, std::ios::binary | std::ios::ate);
    if (!src || src.tellg() <= 0)
      throw std::runtime_error("Missing field");
    std::vector<Triangle> faces(src.tellg() / sizeof(Triangle));
    src.seekg(0);
    src.read((char *)faces.data(), faces.size() * sizeof(Triangle));
    field.upload(faces);
    faces.clear();
    auto load = [&](const char *name, V color) {
      std::ifstream in(folder + "/" + name + ".stl", std::ios::binary);
      in.exceptions(std::ios::badbit | std::ios::failbit);
      in.seekg(80);
      uint32_t size;
      in.read((char *)&size, 4);
      for (uint32_t i = 0; i < size; ++i) {
        Triangle t;
        in.ignore(12);
        in.read((char *)&t.a, 36);
        in.ignore(2);
        t.color = color;
        faces.push_back(t);
      }
    };
    V body(.42, .49, .54);
    load("chassis_body", body);
    load("wheels", {.062, .077, .095});
    load("chassis_armor", {.97, .12, .075});
    base.upload(faces);
    faces.clear();
    load("yaw_body", body);
    load("yaw_sensors", {.06, .61, .8});
    turret.upload(faces);
    faces.clear();
    load("roll_body", {.64, .72, .78});
    head.upload(faces);
    shader.addShaderFromSourceCode(QOpenGLShader::Vertex, R"(
            #version 330
            layout(location=0) in vec3 xyz;
            layout(location=1) in vec3 normal;
            layout(location=2) in vec3 material;
            uniform mat4 model, camera;
            out vec3 p,n,c;
            void main(){
                p=(model*vec4(xyz,1)).xyz;
                n=mat3(model)*normal;
                c=material;
                gl_Position=camera*vec4(p,1);
            })");
    shader.addShaderFromSourceCode(QOpenGLShader::Fragment, R"(
            #version 330
            in vec3 p,n,c;
            uniform vec3 eye,robot;
            uniform int isField;
            out vec4 pixel;
            void main(){
                vec3 v=normalize(eye-p), u=dot(n,v)<0?-n:n;
                vec3 l=normalize(vec3(-.5,.75,1.0));
                float light=.51+.17*u.z+.49*max(dot(l,u),0.);
                vec3 rgb=pow(c,vec3(.81))*light*vec3(.95,1.,1.045);
                if(isField==1){
                    vec2 d=p.xy-robot.xy;
                    float r=length(d);
                    rgb*=1.-.65*(1.-smoothstep(.15,.47,r))*step(p.z,robot.z+.02);
                    if(abs(p.z-robot.z+.08)<.08 && abs(u.z)>.90){
                        float rim=1.-smoothstep(.005,.011,abs(r-.459));
                        rgb=mix(rgb,vec3(.16,.97,.91),rim*.87);
                    }
                }else{
                    rgb+=.28*pow(max(dot(u,normalize(l+v)),0.),20.);
                }
                pixel=vec4(rgb,1.);
            })");
    if (!shader.link())
      throw std::runtime_error("GL shader link failed");
  }
  void render(unsigned char *pixels, const double *s) {
    V p(s[0], s[1], s[2]), look(s[8], s[9], s[10]);
    V eye = look + V(.33, -.65, 1.).normalized() * s[11];
    Matrix camera;
    camera.perspective(42, float(w) / h, .055, 55);
    camera.lookAt(eye, look, {0, 0, 1});
    frame->bind();
    glViewport(0, 0, w, h);
    glEnable(GL_DEPTH_TEST);
    glClearColor(.075, .115, .17, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    shader.bind();
    shader.setUniformValue("camera", camera);
    shader.setUniformValue("robot", p);
    shader.setUniformValue("eye", eye);
    Matrix m;
    shader.setUniformValue("isField", 1);
    shader.setUniformValue("model", m);
    field.draw();
    shader.setUniformValue("isField", 0);
    m.translate(p);
    m.rotate(s[3], 0, 0, 1);
    m.rotate(s[4], 0, 1, 0);
    m.rotate(s[5], 1, 0, 0);
    shader.setUniformValue("model", m);
    base.draw();
    m.rotate(s[6], 0, 0, 1);
    shader.setUniformValue("model", m);
    turret.draw();
    m.translate(.005862518, .015803345, .087848857);
    m.rotate(-s[7], 1, 0, 0);
    shader.setUniformValue("model", m);
    head.draw();
    shader.release();
    QOpenGLFramebufferObject::blitFramebuffer(copy, frame);
    copy->bind();
    glReadPixels(0, 0, w, h, GL_BGRA, GL_UNSIGNED_BYTE, pixels);
  }
  ~Studio() {
    delete frame;
    delete copy;
  }
};
extern "C" Studio *start(int w, int h, const char *folder, const char *geo) {
  try {
    auto s = new Studio;
    s->init(w, h, folder, geo);
    return s;
  } catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    return nullptr;
  }
}
extern "C" void render(Studio *s, unsigned char *pixels, const double *state) {
  s->render(pixels, state);
}
extern "C" void finish(Studio *s) { delete s; }
