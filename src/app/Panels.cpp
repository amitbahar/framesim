#include "Panels.hpp"
#include "Renderer.hpp"
#include <algorithm>
#include <imgui.h>
#include <string>

static bool drag(const char* label, double& x, float speed = 0.05f) {
    return ImGui::DragScalar(label, ImGuiDataType_Double, &x, speed, nullptr, nullptr, "%.2f");
}
static bool drag(const char* label, Vec2& v, float speed = 0.05f) {
    return ImGui::DragScalarN(label, ImGuiDataType_Double, &v.x, 2, speed, nullptr, nullptr, "%.2f");
}

static ImVec4 imColor(Color c) { return {c.r / 255.0f, c.g / 255.0f, c.b / 255.0f, 1}; }

// Default layout: each panel starts in its own corner of the window, given as
// (0 or 1, 0 or 1). It applies only until the user moves or resizes the panel;
// from then on ImGui restores the layout from imgui.ini.
static void placePanel(ImVec2 corner, ImVec2 size) {
    const ImGuiViewport* vp = ImGui::GetMainViewport();
    const float margin = 10;
    ImVec2 pos{vp->WorkPos.x + margin + corner.x * (vp->WorkSize.x - 2 * margin),
               vp->WorkPos.y + margin + corner.y * (vp->WorkSize.y - 2 * margin)};
    ImGui::SetNextWindowPos(pos, ImGuiCond_FirstUseEver, corner);
    ImGui::SetNextWindowSize(size, ImGuiCond_FirstUseEver);
}

static void simulationPanel(World& w, View& view, Controls& c) {
    placePanel({0, 0}, {340, 170});
    ImGui::Begin("Simulation");
    ImGui::Text("t = %.2f", w.time);
    ImGui::Checkbox("Paused", &c.paused);
    ImGui::SameLine();
    if (ImGui::Button("Step")) c.step = true;
    ImGui::SliderFloat("Speed", &c.timeScale, 0.1f, 10, "%.2fx", ImGuiSliderFlags_Logarithmic);
    int integrator = int(w.integrator);
    if (ImGui::Combo("Integrator", &integrator, "RK4\0Velocity Verlet\0")) w.integrator = Integrator(integrator);
    ImGui::Checkbox("Trails", &view.trails);
    ImGui::SameLine();
    ImGui::Checkbox("Force arrows", &view.arrows);
    ImGui::SliderFloat("Force scale", &view.forceScale, 1, 500, "%.0f px", ImGuiSliderFlags_Logarithmic);
    ImGui::End();
}

static void editForce(Force& f) {
    if (auto* c = dynamic_cast<ConstantForce*>(&f)) drag("constant F", c->f);
    else if (auto* g = dynamic_cast<Gravity*>(&f)) drag("gravity g", g->g);
    else if (auto* d = dynamic_cast<Drag*>(&f)) drag("drag k", d->k);
}

// Chooses a particle; with `fixedPoint`, -1 is offered as a fixed world point.
static void particleCombo(const char* label, int& index, int count, bool fixedPoint) {
    auto name = [](int i) { return i < 0 ? std::string("fixed point") : "particle " + std::to_string(i); };
    if (!ImGui::BeginCombo(label, name(index).c_str())) return;
    for (int i = fixedPoint ? -1 : 0; i < count; ++i)
        if (ImGui::Selectable(name(i).c_str(), i == index)) index = i;
    ImGui::EndCombo();
}

static void interactions(World& w, const View& view) {
    ImGui::SeparatorText("Interactions");
    ImGui::Checkbox("Mutual gravity", &w.mutualGravity);
    if (w.mutualGravity) {
        drag("G", w.G);
        drag("softening", w.softening, 0.005f);
        w.softening = std::max(w.softening, 0.0);
    }

    ImGui::PushID("springs");
    for (int k = 0; k < int(w.springs.size()); ++k) {
        Spring& s = w.springs[k];
        ImGui::PushID(k);
        ImGui::Text("spring %d", k);
        ImGui::SameLine();
        bool remove = ImGui::SmallButton("remove");
        particleCombo("from", s.a, int(w.particles.size()), false);
        particleCombo("to", s.b, int(w.particles.size()), true);
        if (s.b < 0) drag("anchor", s.anchor);
        drag("stiffness", s.k);
        drag("rest length", s.rest);
        s.k = std::max(s.k, 0.0);
        s.rest = std::max(s.rest, 0.0);
        ImGui::PopID();
        if (remove) w.springs.erase(w.springs.begin() + k--);
    }
    ImGui::PopID();

    // A new spring ties the selected particle to a fixed point at the origin.
    ImGui::BeginDisabled(w.particles.empty());
    if (ImGui::Button("+ spring")) w.springs.emplace_back().a = std::max(view.selected, 0);
    ImGui::EndDisabled();
}

static void scenePanel(World& w, View& view) {
    placePanel({0, 1}, {340, 590});
    ImGui::Begin("Scene");

    ImGui::SeparatorText("Forces");
    for (int i = 0; i < int(w.forces.size()); ++i) {
        ImGui::PushID(i);
        ImGui::Text("%d", i);
        ImGui::SameLine();
        editForce(*w.forces[i]);
        ImGui::PopID();
    }
    if (ImGui::Button("+ constant")) w.addForce<ConstantForce>(Vec2{1, 0});
    ImGui::SameLine();
    if (ImGui::Button("+ gravity")) w.addForce<Gravity>();
    ImGui::SameLine();
    if (ImGui::Button("+ drag")) w.addForce<Drag>();

    interactions(w, view);

    ImGui::SeparatorText("Particles");
    for (int i = 0; i < int(w.particles.size()); ++i) {
        std::string label = "particle " + std::to_string(i);
        ImGui::PushStyleColor(ImGuiCol_Text, imColor(particleColor(i)));
        if (ImGui::Selectable(label.c_str(), view.selected == i)) view.selected = i;
        ImGui::PopStyleColor();
    }
    if (ImGui::Button("Add particle")) {
        w.particles.emplace_back();
        view.selected = int(w.particles.size()) - 1;
    }

    if (view.selected >= 0) {
        Particle& p = w.particles[view.selected];
        ImGui::SeparatorText("Selected particle (world coordinates)");
        drag("mass", p.m, 0.01f);
        p.m = std::max(p.m, 0.01);
        if (drag("position", p.r)) p.trail.clear();
        drag("velocity", p.v);
        for (int id = 0; id < int(w.forces.size()); ++id) {
            auto it = std::find(p.forces.begin(), p.forces.end(), id);
            bool attached = it != p.forces.end();
            std::string label = std::to_string(id) + " " + std::string(w.forces[id]->name());
            if (ImGui::Checkbox(label.c_str(), &attached)) {
                if (attached) p.forces.push_back(id);
                else p.forces.erase(it);
            }
            ImGui::SameLine();
        }
        ImGui::NewLine();
        if (ImGui::Button("Delete particle")) {
            w.removeParticle(view.selected);
            view.selected = -1;
        }
    }
    ImGui::End();
}

static void editMotion(Motion& m) {
    if (auto* l = dynamic_cast<Linear*>(&m)) {
        drag("R0", l->r0);
        drag("V", l->v0);
        drag("A", l->a0);
    } else if (auto* r = dynamic_cast<Rotation*>(&m)) {
        drag("theta0", r->theta0);
        drag("omega", r->omega0);
        drag("alpha", r->alpha0);
    } else if (auto* c = dynamic_cast<Orbit*>(&m)) {
        drag("orbit radius", c->radius);
        drag("orbit omega", c->w);
        drag("orbit phase", c->phase);
    } else if (auto* s = dynamic_cast<Oscillation*>(&m)) {
        drag("amplitude", s->amplitude);
        drag("osc. omega", s->w);
        drag("osc. phase", s->phase);
    }
}

static void framesPanel(World& w, View& view) {
    placePanel({1, 0}, {340, 330});
    ImGui::Begin("Frames");
    int removeFrame = -1;
    for (int i = 0; i < int(w.frames.size()); ++i) {
        Frame& f = w.frames[i];
        ImGui::PushID(i);
        if (ImGui::RadioButton(f.name.c_str(), view.frame == i)) view.frame = i;
        if (i > 0 && ImGui::TreeNode("motion")) {  // the lab frame stays inertial
            auto& parts = f.motion.parts;
            for (int k = 0; k < int(parts.size()); ++k) {
                ImGui::PushID(k);
                editMotion(*parts[k]);
                bool remove = ImGui::SmallButton("remove");
                ImGui::Separator();
                ImGui::PopID();
                if (remove) parts.erase(parts.begin() + k--);
            }
            if (ImGui::SmallButton("+ linear")) f.motion.add<Linear>();
            ImGui::SameLine();
            if (ImGui::SmallButton("+ rotation")) f.motion.add<Rotation>();
            ImGui::SameLine();
            if (ImGui::SmallButton("+ orbit")) f.motion.add<Orbit>();
            ImGui::SameLine();
            if (ImGui::SmallButton("+ oscillation")) f.motion.add<Oscillation>();
            if (ImGui::SmallButton("delete frame")) removeFrame = i;
            ImGui::TreePop();
        }
        ImGui::PopID();
    }
    if (ImGui::Button("Add frame")) w.frames.push_back({"frame " + std::to_string(w.frames.size()), {}});
    if (removeFrame > 0) {
        w.frames.erase(w.frames.begin() + removeFrame);
        if (view.frame == removeFrame) view.frame = 0;
        else if (view.frame > removeFrame) --view.frame;
    }
    ImGui::End();
}

static void forceRow(const std::string& name, Vec2 f, Color c) {
    ImGui::TextColored(imColor(c), "%s", name.c_str());
    ImGui::SameLine(110);
    ImGui::Text("(%8.3f, %8.3f)   |F| = %.3f", f.x, f.y, length(f));
}

static void inspectorPanel(const World& w, const View& view) {
    if (view.selected < 0) return;
    const Particle& p = w.particles[view.selected];
    const Frame& f = w.frames[view.frame];
    ForceReport rep = f.report(view.selected, w, w.time);
    Vec2 r = f.toFramePos(p.r, w.time), v = f.toFrameVel(p.r, p.v, w.time);

    placePanel({1, 1}, {460, 260});
    ImGui::Begin("Inspector");
    ImGui::Text("particle %d in frame \"%s\"", view.selected, f.name.c_str());
    ImGui::Text("r' = (%.3f, %.3f)   v' = (%.3f, %.3f)", r.x, r.y, v.x, v.y);

    ImGui::SeparatorText("Real forces");
    for (auto& [name, force] : rep.real) forceRow(name, force, realColor);
    if (view.frame > 0) {
        ImGui::SeparatorText("Fictitious forces");
        for (int k = 0; k < int(rep.fictitious.size()); ++k)
            forceRow(rep.fictitious[k].first, rep.fictitious[k].second, fictitiousColors[k]);
    }

    ImGui::SeparatorText("Consistency check");
    forceRow("sum F", rep.sum, netColor);
    forceRow("m a'", rep.measuredMA, netColor);
    ImGui::Text("residual = %.2e", length(rep.sum - rep.measuredMA));
    ImGui::End();
}

void drawPanels(World& w, View& view, Controls& controls) {
    simulationPanel(w, view, controls);
    scenePanel(w, view);
    framesPanel(w, view);
    inspectorPanel(w, view);
}
