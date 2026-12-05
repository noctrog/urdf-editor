#include <command.h>
#include <doctest/doctest.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <memory>
#include <tuple>

namespace {

Model makeCpuOnlyModel() {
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
    return model;
}

struct CpuMockGeometry : public urdf::GeometryType {
    Model generateGeometry() override { return makeCpuOnlyModel(); }
    urdf::GeometryTypePtr clone() const override { return std::make_shared<CpuMockGeometry>(); }
};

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
    vis.geometry.type = std::make_shared<CpuMockGeometry>();
    link->link.visual.push_back(vis);
    if (add_model) {
        link->visual_models.push_back(makeCpuOnlyModel());
    }

    urdf::Collision col;
    col.geometry.type = std::make_shared<CpuMockGeometry>();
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

    urdf::TreeNodePtr selected = joint1;
    urdf::OriginRawPtr origin_ptr = nullptr;

    auto cmd = std::make_unique<DeleteJointCommand>(joint1, robot, selected, origin_ptr);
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

    urdf::TreeNodePtr selected = joint1;
    urdf::OriginRawPtr origin_ptr = nullptr;

    auto cmd = std::make_unique<DeleteJointCommand>(joint1, robot, selected, origin_ptr);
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

    selected.reset();
    root.reset();
    joint1.reset();
    child1.reset();
    joint2.reset();
    grandchild.reset();
    robot.reset();

    CHECK(w_child1.expired());
    CHECK(w_grandchild.expired());
}

TEST_CASE("DeleteJointCommand executed, undone, redone, and destroyed unloads subtree models") {
    auto [robot, root, joint1, child1, joint2, grandchild] = makeMultiLevelRobot();
    attachMockVisualAndCollision(child1, true);
    attachMockVisualAndCollision(grandchild, true);

    urdf::LinkNodeWeakPtr w_child1 = child1;
    urdf::LinkNodeWeakPtr w_grandchild = grandchild;

    urdf::TreeNodePtr selected = joint1;
    urdf::OriginRawPtr origin_ptr = nullptr;

    auto cmd = std::make_unique<DeleteJointCommand>(joint1, robot, selected, origin_ptr);
    cmd->execute();
    cmd->undo();
    cmd->execute();

    // Keep temporary LinkNodePtrs across command destruction to verify models are cleared.
    joint1.reset();
    joint2.reset();

    cmd.reset();

    CHECK(child1->visual_models.empty());
    CHECK(child1->collision_models.empty());
    CHECK(grandchild->visual_models.empty());
    CHECK(grandchild->collision_models.empty());

    child1.reset();
    grandchild.reset();

    CHECK(w_child1.expired());
    CHECK(w_grandchild.expired());

    robot.reset();
}

TEST_CASE("CloneSubtreeCommand executed and destroyed keeps cloned models owned by Robot") {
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
