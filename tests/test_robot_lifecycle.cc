#include <command.h>
#include <doctest/doctest.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <memory>
#include <optional>
#include <string>
#include <tuple>

namespace {

OwnedModel makeCpuOnlyModel() {
    Model model{};
    model.transform = MatrixIdentity();
    model.meshCount = 1;
    model.materialCount = 1;
    model.meshes = static_cast<::Mesh*>(RL_CALLOC(1, sizeof(::Mesh)));
    model.meshes[0].vertexCount = 3;
    model.meshes[0].triangleCount = 1;
    model.meshes[0].vertices = static_cast<float*>(RL_CALLOC(9, sizeof(float)));
    model.materials = static_cast<::Material*>(RL_CALLOC(1, sizeof(::Material)));
    model.materials[0] = LoadMaterialDefault();
    model.meshMaterial = static_cast<int*>(RL_CALLOC(1, sizeof(int)));
    model.meshMaterial[0] = 0;
    return OwnedModel(model);
}

auto makeMultiLevelRobot() {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);

    auto child1 = std::make_shared<urdf::LinkNode>(urdf::Link("child1"), nullptr);
    auto joint1 = std::make_shared<urdf::JointNode>(
        urdf::Joint("joint1", "root", "child1", "revolute"), root, child1);
    child1->parent = joint1;
    root->children.push_back(joint1);

    auto grandchild = std::make_shared<urdf::LinkNode>(urdf::Link("grandchild"), nullptr);
    auto joint2 = std::make_shared<urdf::JointNode>(
        urdf::Joint("joint2", "child1", "grandchild", "fixed"), child1, grandchild);
    grandchild->parent = joint2;
    child1->children.push_back(joint2);

    auto robot = std::make_shared<urdf::Robot>(root);
    return std::make_tuple(robot, root, joint1, child1, joint2, grandchild);
}

void attachMockVisualAndCollision(const urdf::LinkNodePtr& link, bool add_model) {
    urdf::Visual vis;
    vis.geometry = urdf::Geometry(urdf::Box{});
    link->link.visual.push_back(vis);
    if (add_model) {
        link->visual_models.push_back(makeCpuOnlyModel());
    }

    urdf::Collision col;
    col.geometry = urdf::Geometry(urdf::Box{});
    link->link.collision.push_back(col);
    if (add_model) {
        link->collision_models.push_back(makeCpuOnlyModel());
    }
}

}  // namespace

TEST_CASE("weak_ptr parent pointers eliminate reference cycles on Robot destruction") {
    urdf::LinkNodeWeakPtr w_root;
    urdf::JointNodeWeakPtr w_joint1;
    urdf::LinkNodeWeakPtr w_child1;
    urdf::JointNodeWeakPtr w_joint2;
    urdf::LinkNodeWeakPtr w_grandchild;

    urdf::RobotPtr robot;
    {
        auto [r, root, joint1, child1, joint2, grandchild] = makeMultiLevelRobot();
        w_root = root;
        w_joint1 = joint1;
        w_child1 = child1;
        w_joint2 = joint2;
        w_grandchild = grandchild;
        robot = std::move(r);
    }

    CHECK_FALSE(w_root.expired());
    CHECK_FALSE(w_joint1.expired());
    CHECK_FALSE(w_child1.expired());
    CHECK_FALSE(w_joint2.expired());
    CHECK_FALSE(w_grandchild.expired());

    // Replacing/resetting Robot must release the entire tree without cycles.
    robot.reset();

    CHECK(w_root.expired());
    CHECK(w_joint1.expired());
    CHECK(w_child1.expired());
    CHECK(w_joint2.expired());
    CHECK(w_grandchild.expired());
}

TEST_CASE("DeleteJointCommand executed and destroyed unloads subtree models and frees nodes") {
    auto [robot, root, joint1, child1, joint2, grandchild] = makeMultiLevelRobot();
    attachMockVisualAndCollision(child1, true);
    attachMockVisualAndCollision(grandchild, true);

    urdf::JointNodeWeakPtr w_joint1 = joint1;
    urdf::LinkNodeWeakPtr w_child1 = child1;
    urdf::JointNodeWeakPtr w_joint2 = joint2;
    urdf::LinkNodeWeakPtr w_grandchild = grandchild;

    auto cmd = std::make_unique<DeleteJointCommand>(joint1, robot);
    joint1.reset();
    child1.reset();
    joint2.reset();
    grandchild.reset();

    cmd->execute();
    CHECK(root->children.empty());
    CHECK_FALSE(w_child1.expired());

    // Destroying the executed command must unload models and free the deleted subtree.
    cmd.reset();

    CHECK(w_joint1.expired());
    CHECK(w_child1.expired());
    CHECK(w_joint2.expired());
    CHECK(w_grandchild.expired());

    robot.reset();
}

TEST_CASE("DeleteJointCommand executed, undone, and destroyed keeps subtree models intact") {
    auto [robot, root, joint1, child1, joint2, grandchild] = makeMultiLevelRobot();
    attachMockVisualAndCollision(child1, true);
    attachMockVisualAndCollision(grandchild, true);

    urdf::LinkNodeWeakPtr w_child1 = child1;
    urdf::LinkNodeWeakPtr w_grandchild = grandchild;

    auto cmd = std::make_unique<DeleteJointCommand>(joint1, robot);
    cmd->execute();
    cmd->undo();
    cmd.reset();

    // Subtree remains attached to Robot and models were not unloaded prematurely.
    REQUIRE(root->children.size() == 1);
    CHECK(child1->visual_models.size() == 1);
    CHECK(child1->collision_models.size() == 1);
    CHECK(grandchild->visual_models.size() == 1);
    CHECK(grandchild->collision_models.size() == 1);
    CHECK_FALSE(w_child1.expired());
    CHECK_FALSE(w_grandchild.expired());

    root.reset();
    joint1.reset();
    child1.reset();
    joint2.reset();
    grandchild.reset();
    robot.reset();

    CHECK(w_child1.expired());
    CHECK(w_grandchild.expired());
}

TEST_CASE("DeleteJointCommand executed, undone, redone, and destroyed releases detached subtree") {
    auto [robot, root, joint1, child1, joint2, grandchild] = makeMultiLevelRobot();
    attachMockVisualAndCollision(child1, true);
    attachMockVisualAndCollision(grandchild, true);

    urdf::LinkNodeWeakPtr w_child1 = child1;
    urdf::LinkNodeWeakPtr w_grandchild = grandchild;

    auto cmd = std::make_unique<DeleteJointCommand>(joint1, robot);
    cmd->execute();
    cmd->undo();
    cmd->execute();

    // Once callers drop their local handles, only the command keeps the detached subtree alive.
    joint1.reset();
    joint2.reset();
    child1.reset();
    grandchild.reset();

    CHECK_FALSE(w_child1.expired());
    CHECK_FALSE(w_grandchild.expired());

    // Destroying the command drops the detached subtree and frees its OwnedModels via RAII.
    cmd.reset();

    CHECK(w_child1.expired());
    CHECK(w_grandchild.expired());

    robot.reset();
}

TEST_CASE("OwnedModel RAII preserves embedded maps across URDF material override and move") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    urdf::Visual vis;
    vis.geometry = urdf::Geometry(urdf::Box{});
    root->link.visual.push_back(vis);

    OwnedModel model = makeCpuOnlyModel();
    MaterialMap orig_map{};
    orig_map.color = GREEN;
    model->materials[0].maps[MATERIAL_MAP_DIFFUSE] = orig_map;
    model.embedded_diffuse_maps = {orig_map};
    CHECK(model.hasEmbeddedMaterials());

    // Move into LinkNode and verify move-from source is zeroed cleanly.
    root->visual_models.push_back(std::move(model));
    CHECK(model->meshCount == 0);
    CHECK(model->materials == nullptr);
    CHECK_FALSE(model.hasEmbeddedMaterials());

    urdf::Material red_mat;
    red_mat.name = "red";
    red_mat.rgba = Vector4{1.0F, 0.0F, 0.0F, 1.0F};
    auto robot = std::make_shared<urdf::Robot>(
        root, std::map<std::string, urdf::Material>{{"red", red_mat}});

    // Applying a URDF material overrides the diffuse color without losing embedded_diffuse_maps.
    root->link.visual[0].material_name = "red";
    robot->updateMaterial(root);
    CHECK(root->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.r == 255);
    CHECK(root->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.g == 0);
    CHECK(root->visual_models[0].hasEmbeddedMaterials());

    // Clearing the URDF material restores the embedded diffuse color directly from OwnedModel.
    root->link.visual[0].material_name = std::nullopt;
    robot->updateMaterial(root);
    CHECK(root->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.r == GREEN.r);
    CHECK(root->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.g == GREEN.g);
    CHECK(root->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.b == GREEN.b);

    // Move-assignment releases the overwritten model and transfers ownership cleanly;
    // self-move-assignment must leave the slot intact.
    OwnedModel slot = makeCpuOnlyModel();
    slot->materials[0].maps[MATERIAL_MAP_DIFFUSE].color = BLUE;
    OwnedModel replacement = makeCpuOnlyModel();
    replacement->materials[0].maps[MATERIAL_MAP_DIFFUSE].color = YELLOW;
    slot = std::move(replacement);
    CHECK(replacement->meshCount == 0);
    CHECK(replacement->materials == nullptr);
    REQUIRE(slot->meshCount == 1);
    CHECK(slot->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.r == YELLOW.r);
    CHECK(slot->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.g == YELLOW.g);

    OwnedModel* self_ptr = &slot;
    slot = std::move(*self_ptr);
    REQUIRE(slot->meshCount == 1);
    CHECK(slot->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.r == YELLOW.r);
}

TEST_CASE("CloneSubtreeCommand executed and destroyed keeps cloned models owned by Robot") {
    urdf::ScopedGeometryModelFactory cpu_models(
        [](const urdf::Geometry&, bool) { return makeCpuOnlyModel(); });
    auto [robot, root, joint1, child1, joint2, grandchild] = makeMultiLevelRobot();
    attachMockVisualAndCollision(child1, false);
    attachMockVisualAndCollision(grandchild, false);

    Shader shader{};
    CommandBuffer cb;
    cb.add(std::make_shared<CloneSubtreeCommand>(child1, robot, shader));
    cb.execute();

    REQUIRE(root->children.size() == 2);
    auto cloned_joint = root->children[1];
    auto cloned_child = cloned_joint->child;
    REQUIRE(cloned_child->children.size() == 1);
    auto cloned_grandchild = cloned_child->children[0]->child;

    CHECK(cloned_child->visual_models.size() == 1);
    CHECK(cloned_child->collision_models.size() == 1);
    CHECK(cloned_grandchild->visual_models.size() == 1);
    CHECK(cloned_grandchild->collision_models.size() == 1);

    urdf::JointNodeWeakPtr w_cloned_joint = cloned_joint;
    urdf::LinkNodeWeakPtr w_cloned_child = cloned_child;
    urdf::LinkNodeWeakPtr w_cloned_grandchild = cloned_grandchild;
    cloned_joint.reset();
    cloned_child.reset();
    cloned_grandchild.reset();

    // Dropping the command history leaves cloned subtree alive inside Robot.
    cb.reset();
    CHECK(root->children.size() == 2);
    CHECK_FALSE(w_cloned_joint.expired());
    CHECK_FALSE(w_cloned_child.expired());
    CHECK_FALSE(w_cloned_grandchild.expired());
    CHECK(root->children[1]->child->visual_models.size() == 1);

    root.reset();
    joint1.reset();
    child1.reset();
    joint2.reset();
    grandchild.reset();
    robot.reset();

    CHECK(w_cloned_joint.expired());
    CHECK(w_cloned_child.expired());
    CHECK(w_cloned_grandchild.expired());
}

TEST_CASE("CloneSubtreeCommand executed, undone, and abandoned unloads cloned subtree models") {
    urdf::ScopedGeometryModelFactory cpu_models(
        [](const urdf::Geometry&, bool) { return makeCpuOnlyModel(); });
    auto [robot, root, joint1, child1, joint2, grandchild] = makeMultiLevelRobot();
    attachMockVisualAndCollision(child1, false);
    attachMockVisualAndCollision(grandchild, false);

    Shader shader{};
    CommandBuffer cb;
    cb.add(std::make_shared<CloneSubtreeCommand>(child1, robot, shader));
    cb.execute();

    REQUIRE(root->children.size() == 2);
    urdf::JointNodeWeakPtr w_cloned_joint = root->children[1];
    urdf::LinkNodeWeakPtr w_cloned_child = root->children[1]->child;
    urdf::LinkNodeWeakPtr w_cloned_grandchild = root->children[1]->child->children[0]->child;

    cb.undo();
    CHECK(root->children.size() == 1);
    CHECK_FALSE(w_cloned_child.expired());

    // Executing a new command abandons the undone CloneSubtreeCommand redo branch.
    cb.add(std::make_shared<CreateJointCommand>("other_joint", root, robot));
    cb.execute();

    CHECK(w_cloned_joint.expired());
    CHECK(w_cloned_child.expired());
    CHECK(w_cloned_grandchild.expired());

    cb.reset();
    robot.reset();
}

TEST_CASE("CloneSubtreeCommand executed, undone, redone, and destroyed keeps cloned models") {
    urdf::ScopedGeometryModelFactory cpu_models(
        [](const urdf::Geometry&, bool) { return makeCpuOnlyModel(); });
    auto [robot, root, joint1, child1, joint2, grandchild] = makeMultiLevelRobot();
    attachMockVisualAndCollision(child1, false);

    Shader shader{};
    CommandBuffer cb;
    cb.add(std::make_shared<CloneSubtreeCommand>(child1, robot, shader));
    cb.execute();

    REQUIRE(root->children.size() == 2);
    urdf::LinkNodeWeakPtr w_cloned_child = root->children[1]->child;

    cb.undo();
    CHECK(root->children.size() == 1);

    cb.redo();
    REQUIRE(root->children.size() == 2);
    CHECK(root->children[1]->child->visual_models.size() == 1);
    CHECK(root->children[1]->child->collision_models.size() == 1);

    cb.reset();
    CHECK_FALSE(w_cloned_child.expired());

    root.reset();
    joint1.reset();
    child1.reset();
    joint2.reset();
    grandchild.reset();
    robot.reset();

    CHECK(w_cloned_child.expired());
}

TEST_CASE("LinkNode lockstep helpers, buildGeometry idempotency, and nested model factories") {
    int outer_calls = 0;
    int inner_calls = 0;
    urdf::ScopedGeometryModelFactory outer([&](const urdf::Geometry&, bool) {
        ++outer_calls;
        return makeCpuOnlyModel();
    });

    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    // Start with a headless visual/collision (models empty), then append/insert in lockstep.
    urdf::Visual v0;
    v0.name = "v0";
    v0.geometry = urdf::Geometry(urdf::Box{});
    root->link.visual.push_back(v0);

    urdf::Visual v1;
    v1.name = "v1";
    v1.geometry = urdf::Geometry(urdf::Sphere(0.5F));
    root->appendVisual(v1, urdf::generateGeometryModel(v1.geometry, true));
    REQUIRE(root->link.visual.size() == 2);
    REQUIRE(root->visual_models.size() == 2);
    CHECK(root->visualModel(0)->meshCount == 0);
    CHECK(root->visualModel(1)->meshCount == 1);
    CHECK(root->visualModel(2) == nullptr);
    CHECK(outer_calls == 1);

    // Nested factory overrides outer and restores outer cleanly on scope exit.
    {
        urdf::ScopedGeometryModelFactory inner([&](const urdf::Geometry&, bool) {
            ++inner_calls;
            return makeCpuOnlyModel();
        });
        urdf::Collision c0;
        c0.geometry = urdf::Geometry(urdf::Cylinder(0.2F, 1.0F));
        root->insertCollision(0, c0, urdf::generateGeometryModel(c0.geometry, false));
        REQUIRE(root->link.collision.size() == 1);
        REQUIRE(root->collision_models.size() == 1);
        CHECK(root->collisionModel(0)->meshCount == 1);
        CHECK(inner_calls == 1);
        CHECK(outer_calls == 1);
    }

    // Repeated buildGeometry() calls must remain idempotent and use the restored outer factory.
    auto robot = std::make_shared<urdf::Robot>(root);
    robot->buildGeometry();
    robot->buildGeometry();
    CHECK(root->visual_models.size() == 2);
    CHECK(root->collision_models.size() == 1);
    CHECK(outer_calls == 7);  // 1 earlier + 2 * (2 visuals + 1 collision)
    CHECK(inner_calls == 1);
}

TEST_CASE("urdf value types equality, inequality, and single-field sensitivity") {
    {
        const urdf::Origin base(Vector3{1.0f, 2.0f, 3.0f}, Vector3{0.25f, 0.5f, 0.75f});
        const urdf::Origin same("1 2 3", "0.25 0.5 0.75");
        CHECK(base == same);
        CHECK_FALSE(base != same);
        CHECK(base != urdf::Origin(Vector3{9.0f, 2.0f, 3.0f}, Vector3{0.25f, 0.5f, 0.75f}));
        CHECK(base != urdf::Origin(Vector3{1.0f, 9.0f, 3.0f}, Vector3{0.25f, 0.5f, 0.75f}));
        CHECK(base != urdf::Origin(Vector3{1.0f, 2.0f, 9.0f}, Vector3{0.25f, 0.5f, 0.75f}));
        CHECK(base != urdf::Origin(Vector3{1.0f, 2.0f, 3.0f}, Vector3{1.25f, 0.5f, 0.75f}));
        CHECK(base != urdf::Origin(Vector3{1.0f, 2.0f, 3.0f}, Vector3{0.25f, 1.5f, 0.75f}));
        CHECK(base != urdf::Origin(Vector3{1.0f, 2.0f, 3.0f}, Vector3{0.25f, 0.5f, 1.75f}));
        CHECK_FALSE(base == urdf::Origin{});
    }

    {
        const urdf::Box base(Vector3{1.0f, 2.0f, 3.0f});
        CHECK(base == urdf::Box("1 2 3"));
        CHECK_FALSE(base != urdf::Box(Vector3{1.0f, 2.0f, 3.0f}));
        CHECK(base != urdf::Box(Vector3{9.0f, 2.0f, 3.0f}));
        CHECK(base != urdf::Box(Vector3{1.0f, 9.0f, 3.0f}));
        CHECK(base != urdf::Box(Vector3{1.0f, 2.0f, 9.0f}));
    }

    {
        const urdf::Cylinder base(0.5f, 2.0f);
        CHECK(base == urdf::Cylinder("0.5", "2.0"));
        CHECK_FALSE(base != urdf::Cylinder(0.5f, 2.0f));
        CHECK(base != urdf::Cylinder(0.7f, 2.0f));
        CHECK(base != urdf::Cylinder(0.5f, 3.0f));
        CHECK_FALSE(base == urdf::Cylinder{});
    }

    {
        const urdf::Sphere base(1.5f);
        CHECK(base == urdf::Sphere("1.5"));
        CHECK_FALSE(base != urdf::Sphere(1.5f));
        CHECK(base != urdf::Sphere(2.5f));
        CHECK_FALSE(base == urdf::Sphere{});
    }

    {
        const urdf::Mesh base("a.stl", "/abs/a.stl", Vector3{1.0f, 2.0f, 3.0f});
        CHECK(base == urdf::Mesh("a.stl", "/abs/a.stl", Vector3{1.0f, 2.0f, 3.0f}));
        CHECK_FALSE(base != urdf::Mesh("a.stl", "/abs/a.stl", Vector3{1.0f, 2.0f, 3.0f}));
        CHECK(base != urdf::Mesh("b.stl", "/abs/a.stl", Vector3{1.0f, 2.0f, 3.0f}));
        CHECK(base != urdf::Mesh("a.stl", "/abs/b.stl", Vector3{1.0f, 2.0f, 3.0f}));
        CHECK(base != urdf::Mesh("a.stl", "/abs/a.stl", Vector3{9.0f, 2.0f, 3.0f}));
        CHECK(base != urdf::Mesh("a.stl", "/abs/a.stl", Vector3{1.0f, 9.0f, 3.0f}));
        CHECK(base != urdf::Mesh("a.stl", "/abs/a.stl", Vector3{1.0f, 2.0f, 9.0f}));
    }

    {
        const urdf::Inertia base(1.0f, 2.0f, 3.0f, 0.1f, 0.2f, 0.3f);
        CHECK(base == urdf::Inertia(1.0f, 2.0f, 3.0f, 0.1f, 0.2f, 0.3f));
        CHECK_FALSE(base != urdf::Inertia(1.0f, 2.0f, 3.0f, 0.1f, 0.2f, 0.3f));
        CHECK(base != urdf::Inertia(9.0f, 2.0f, 3.0f, 0.1f, 0.2f, 0.3f));
        CHECK(base != urdf::Inertia(1.0f, 9.0f, 3.0f, 0.1f, 0.2f, 0.3f));
        CHECK(base != urdf::Inertia(1.0f, 2.0f, 9.0f, 0.1f, 0.2f, 0.3f));
        CHECK(base != urdf::Inertia(1.0f, 2.0f, 3.0f, 0.9f, 0.2f, 0.3f));
        CHECK(base != urdf::Inertia(1.0f, 2.0f, 3.0f, 0.1f, 0.9f, 0.3f));
        CHECK(base != urdf::Inertia(1.0f, 2.0f, 3.0f, 0.1f, 0.2f, 0.9f));
        CHECK_FALSE(base == urdf::Inertia{});
    }

    {
        const urdf::Inertial base("1 2 3", "0 0 0", 5.0f, 1.0f, 2.0f, 3.0f, 0.0f, 0.0f, 0.0f);
        CHECK(base == urdf::Inertial("1 2 3", "0 0 0", 5.0f, 1.0f, 2.0f, 3.0f, 0.0f, 0.0f, 0.0f));
        CHECK_FALSE(base !=
                    urdf::Inertial("1 2 3", "0 0 0", 5.0f, 1.0f, 2.0f, 3.0f, 0.0f, 0.0f, 0.0f));
        CHECK(base != urdf::Inertial("9 2 3", "0 0 0", 5.0f, 1.0f, 2.0f, 3.0f, 0.0f, 0.0f, 0.0f));
        CHECK(base != urdf::Inertial("1 2 3", "0 0 0", 6.0f, 1.0f, 2.0f, 3.0f, 0.0f, 0.0f, 0.0f));
        CHECK(base != urdf::Inertial("1 2 3", "0 0 0", 5.0f, 9.0f, 2.0f, 3.0f, 0.0f, 0.0f, 0.0f));
    }

    {
        const urdf::Axis base(Vector3{0.0f, 1.0f, 0.0f});
        CHECK(base == urdf::Axis("0 1 0"));
        CHECK_FALSE(base != urdf::Axis(Vector3{0.0f, 1.0f, 0.0f}));
        CHECK(base != urdf::Axis(Vector3{1.0f, 1.0f, 0.0f}));
        CHECK(base != urdf::Axis(Vector3{0.0f, 0.0f, 0.0f}));
        CHECK(base != urdf::Axis(Vector3{0.0f, 1.0f, 1.0f}));
    }

    {
        const urdf::Dynamics base(0.5f, 0.25f);
        CHECK(base == urdf::Dynamics(0.5f, 0.25f));
        CHECK_FALSE(base != urdf::Dynamics(0.5f, 0.25f));
        CHECK(base != urdf::Dynamics(0.9f, 0.25f));
        CHECK(base != urdf::Dynamics(0.5f, 0.9f));
        CHECK(base != urdf::Dynamics{});
    }

    {
        const urdf::Limit base(-1.5f, 1.5f, 10.0f, 2.0f);
        CHECK(base == urdf::Limit(-1.5f, 1.5f, 10.0f, 2.0f));
        CHECK_FALSE(base != urdf::Limit(-1.5f, 1.5f, 10.0f, 2.0f));
        CHECK(base != urdf::Limit(-2.0f, 1.5f, 10.0f, 2.0f));
        CHECK(base != urdf::Limit(-1.5f, 2.0f, 10.0f, 2.0f));
        CHECK(base != urdf::Limit(-1.5f, 1.5f, 20.0f, 2.0f));
        CHECK(base != urdf::Limit(-1.5f, 1.5f, 10.0f, 4.0f));
    }

    {
        const urdf::Mimic base{"leader", 2.0f, 0.5f};
        CHECK(base == urdf::Mimic{"leader", 2.0f, 0.5f});
        CHECK_FALSE(base != urdf::Mimic{"leader", 2.0f, 0.5f});
        CHECK(base != urdf::Mimic{"other", 2.0f, 0.5f});
        CHECK(base != urdf::Mimic{"leader", 3.0f, 0.5f});
        CHECK(base != urdf::Mimic{"leader", 2.0f, 1.5f});
        CHECK_FALSE(base == urdf::Mimic{});
    }

    {
        const urdf::Calibration base{0.2f, -0.4f};
        CHECK(base == urdf::Calibration{0.2f, -0.4f});
        CHECK_FALSE(base != urdf::Calibration{0.2f, -0.4f});
        CHECK(base != urdf::Calibration{0.9f, -0.4f});
        CHECK(base != urdf::Calibration{0.2f, 0.9f});
        CHECK_FALSE(base == urdf::Calibration{});
    }

    {
        const urdf::SafetyController base{1.0f, 2.0f, -0.5f, 0.5f};
        CHECK(base == urdf::SafetyController{1.0f, 2.0f, -0.5f, 0.5f});
        CHECK_FALSE(base != urdf::SafetyController{1.0f, 2.0f, -0.5f, 0.5f});
        CHECK(base != urdf::SafetyController{9.0f, 2.0f, -0.5f, 0.5f});
        CHECK(base != urdf::SafetyController{1.0f, 9.0f, -0.5f, 0.5f});
        CHECK(base != urdf::SafetyController{1.0f, 2.0f, -9.5f, 0.5f});
        CHECK(base != urdf::SafetyController{1.0f, 2.0f, -0.5f, 9.5f});
        CHECK_FALSE(base == urdf::SafetyController{});
    }
}

TEST_CASE(
    "urdf::Geometry variant predicates, bool conversion, accessors, and value-copy semantics") {
    const urdf::Geometry empty_geom;
    CHECK_FALSE(empty_geom.hasShape());
    CHECK_FALSE(static_cast<bool>(empty_geom));
    CHECK_FALSE(empty_geom.is<urdf::Box>());
    CHECK_FALSE(empty_geom.is<urdf::Cylinder>());
    CHECK_FALSE(empty_geom.is<urdf::Sphere>());
    CHECK_FALSE(empty_geom.is<urdf::Mesh>());
    CHECK(empty_geom.as<urdf::Box>() == nullptr);
    CHECK(empty_geom == urdf::Geometry{});
    CHECK_FALSE(empty_geom != urdf::Geometry{});

    urdf::Geometry box_geom(urdf::Box(Vector3{1.0f, 2.0f, 3.0f}));
    CHECK(box_geom.hasShape());
    CHECK(static_cast<bool>(box_geom));
    CHECK(box_geom.is<urdf::Box>());
    CHECK_FALSE(box_geom.is<urdf::Sphere>());
    CHECK(box_geom.as<urdf::Sphere>() == nullptr);
    CHECK(box_geom != empty_geom);

    urdf::Geometry box_copy = box_geom;
    CHECK(box_copy == box_geom);
    CHECK_FALSE(box_copy != box_geom);
    REQUIRE(box_copy.as<urdf::Box>() != nullptr);
    box_copy.as<urdf::Box>()->size.x = 5.0f;
    CHECK(box_copy != box_geom);
    CHECK(box_geom.as<urdf::Box>()->size.x == doctest::Approx(1.0f));

    const urdf::Geometry cyl_geom(urdf::Cylinder(0.25f, 1.5f));
    const urdf::Geometry sph_geom(urdf::Sphere(0.75f));
    const urdf::Geometry mesh_geom(
        urdf::Mesh("part.stl", "/tmp/part.stl", Vector3{2.0f, 2.0f, 2.0f}));

    CHECK(static_cast<bool>(cyl_geom));
    CHECK(static_cast<bool>(sph_geom));
    CHECK(static_cast<bool>(mesh_geom));
    REQUIRE(cyl_geom.as<urdf::Cylinder>() != nullptr);
    CHECK(cyl_geom.as<urdf::Cylinder>()->length == doctest::Approx(1.5f));
    CHECK(cyl_geom.as<urdf::Mesh>() == nullptr);
    REQUIRE(sph_geom.as<urdf::Sphere>() != nullptr);
    CHECK(sph_geom.as<urdf::Sphere>()->radius == doctest::Approx(0.75f));
    REQUIRE(mesh_geom.as<urdf::Mesh>() != nullptr);
    CHECK(mesh_geom.as<urdf::Mesh>()->filename == "part.stl");

    CHECK(box_geom != cyl_geom);
    CHECK(cyl_geom != sph_geom);
    CHECK(sph_geom != mesh_geom);
    CHECK(mesh_geom ==
          urdf::Geometry(urdf::Mesh("part.stl", "/tmp/part.stl", Vector3{2.0f, 2.0f, 2.0f})));
}

TEST_CASE("urdf::OriginRef resolution, reallocation safety, bounds checks, and clear") {
    auto link = std::make_shared<urdf::LinkNode>(urdf::Link("body"), nullptr);

    urdf::OriginRef ref;
    CHECK_FALSE(ref.isValid());
    CHECK(ref.kind == urdf::OriginRef::Kind::kNone);
    CHECK(ref.index == 0);
    CHECK(ref.resolve(link) == nullptr);
    CHECK(ref.resolveOptional(link) == nullptr);
    CHECK(ref.resolve(nullptr) == nullptr);
    CHECK(ref.resolveOptional(nullptr) == nullptr);

    ref.kind = urdf::OriginRef::Kind::kInertial;
    CHECK(ref.isValid());
    CHECK(ref.resolve(link) == nullptr);
    CHECK(ref.resolveOptional(link) == nullptr);

    link->link.inertial = urdf::Inertial("1 2 3", "0 0 0", 2.0f);
    urdf::Origin* inertial_origin = ref.resolve(link);
    REQUIRE(inertial_origin != nullptr);
    CHECK(*inertial_origin == urdf::Origin(Vector3{1.0f, 2.0f, 3.0f}, Vector3{0.0f, 0.0f, 0.0f}));
    CHECK(ref.resolveOptional(link) == nullptr);

    urdf::Visual v0;
    v0.geometry = urdf::Geometry(urdf::Box{});
    link->appendVisualData(v0);

    urdf::OriginRef vis_ref{urdf::OriginRef::Kind::kVisual, 0};
    CHECK(vis_ref.isValid());
    CHECK(vis_ref.resolve(link) == nullptr);
    std::optional<urdf::Origin>* vis_opt = vis_ref.resolveOptional(link);
    REQUIRE(vis_opt != nullptr);
    *vis_opt = urdf::Origin(Vector3{4.0f, 5.0f, 6.0f}, Vector3{0.0f, 0.0f, 0.0f});
    REQUIRE(vis_ref.resolve(link) != nullptr);
    CHECK(*vis_ref.resolve(link) ==
          urdf::Origin(Vector3{4.0f, 5.0f, 6.0f}, Vector3{0.0f, 0.0f, 0.0f}));

    // Force vector reallocation so OriginRef index stability is verified.
    for (int i = 0; i < 32; ++i) {
        urdf::Visual extra;
        extra.geometry = urdf::Geometry(urdf::Sphere(0.1f));
        link->appendVisualData(extra);
    }
    REQUIRE(vis_ref.resolve(link) != nullptr);
    CHECK(vis_ref.resolve(link)->xyz.x == doctest::Approx(4.0f));

    urdf::Collision c0;
    c0.origin = urdf::Origin(Vector3{-1.0f, 0.0f, 2.0f}, Vector3{0.0f, 0.0f, 0.0f});
    c0.geometry = urdf::Geometry(urdf::Cylinder(0.2f, 1.0f));
    link->appendCollisionData(c0);

    urdf::OriginRef col_ref{urdf::OriginRef::Kind::kCollision, 0};
    REQUIRE(col_ref.resolve(link) != nullptr);
    CHECK(col_ref.resolve(link)->xyz.z == doctest::Approx(2.0f));
    CHECK(col_ref.resolveOptional(link) == &link->link.collision[0].origin);

    const urdf::OriginRef oob_vis{urdf::OriginRef::Kind::kVisual, 999};
    const urdf::OriginRef oob_col{urdf::OriginRef::Kind::kCollision, 999};
    CHECK(oob_vis.resolve(link) == nullptr);
    CHECK(oob_vis.resolveOptional(link) == nullptr);
    CHECK(oob_col.resolve(link) == nullptr);
    CHECK(oob_col.resolveOptional(link) == nullptr);

    urdf::OriginRef to_clear{urdf::OriginRef::Kind::kVisual, 5};
    CHECK(to_clear.isValid());
    to_clear.clear();
    CHECK_FALSE(to_clear.isValid());
    CHECK(to_clear.kind == urdf::OriginRef::Kind::kNone);
    CHECK(to_clear.index == 0);
    CHECK(to_clear.resolve(link) == nullptr);
    CHECK(to_clear.resolveOptional(link) == nullptr);
}

TEST_CASE("urdf::Joint predicates and ParseResult boolean conversion") {
    CHECK(urdf::Joint("j1", "p", "c", "revolute").isArticulated());
    CHECK(urdf::Joint("j2", "p", "c", "continuous").isArticulated());
    CHECK(urdf::Joint("j3", "p", "c", "prismatic").isArticulated());
    CHECK_FALSE(urdf::Joint("j4", "p", "c", "fixed").isArticulated());
    CHECK_FALSE(urdf::Joint("j5", "p", "c", "floating").isArticulated());
    CHECK_FALSE(urdf::Joint("j6", "p", "c", "planar").isArticulated());

    const urdf::Joint unknown_j("j7", "p", "c", "bogus_type");
    CHECK(unknown_j.type == urdf::Joint::kFixed);
    CHECK_FALSE(unknown_j.isArticulated());

    urdf::Joint mim_j("jm", "p", "c", "revolute");
    CHECK_FALSE(mim_j.isMimic());
    mim_j.mimic = urdf::Mimic{"", 1.0f, 0.0f};
    CHECK_FALSE(mim_j.isMimic());
    mim_j.mimic = urdf::Mimic{"j1", 2.0f, -0.5f};
    CHECK(mim_j.isMimic());

    const auto ok_res =
        urdf::buildRobotFromString("<robot name=\"ok_bot\"><link name=\"base\"/></robot>");
    CHECK(ok_res.ok());
    CHECK(static_cast<bool>(ok_res));

    const auto err_res = urdf::buildRobotFromString("<not_valid_urdf");
    CHECK_FALSE(err_res.ok());
    CHECK_FALSE(static_cast<bool>(err_res));
    CHECK_FALSE(err_res.error.empty());
}

TEST_CASE("LinkNode headless data helpers and bounds-checked deletion") {
    auto link = std::make_shared<urdf::LinkNode>(urdf::Link("arm"), nullptr);

    urdf::Visual v0;
    v0.name = "v0";
    v0.geometry = urdf::Geometry(urdf::Box{});
    urdf::Visual v1;
    v1.name = "v1";
    v1.geometry = urdf::Geometry(urdf::Sphere(0.5f));

    link->appendVisualData(v0);
    link->insertVisualData(0, v1);
    link->insertVisualData(99, v0);
    REQUIRE(link->link.visual.size() == 2);
    CHECK(link->visual_models.empty());
    CHECK(link->link.visual[0].name == "v1");
    CHECK(link->link.visual[1].name == "v0");

    link->deleteVisual(-1);
    link->deleteVisual(99);
    CHECK(link->link.visual.size() == 2);
    link->deleteVisual(0);
    REQUIRE(link->link.visual.size() == 1);
    CHECK(link->link.visual[0].name == "v0");

    urdf::Collision c0;
    c0.name = "c0";
    c0.geometry = urdf::Geometry(urdf::Cylinder(0.1f, 0.5f));
    urdf::Collision c1;
    c1.name = "c1";
    c1.geometry = urdf::Geometry(urdf::Box{});

    link->appendCollisionData(c0);
    link->insertCollisionData(0, c1);
    link->insertCollisionData(99, c0);
    REQUIRE(link->link.collision.size() == 2);
    CHECK(link->collision_models.empty());
    CHECK(link->link.collision[0].name == "c1");
    CHECK(link->link.collision[1].name == "c0");

    link->deleteCollision(-1);
    link->deleteCollision(99);
    CHECK(link->link.collision.size() == 2);
    link->deleteCollision(0);
    REQUIRE(link->link.collision.size() == 1);
    CHECK(link->link.collision[0].name == "c0");
    CHECK(link->collisionModel(0) == nullptr);
}
