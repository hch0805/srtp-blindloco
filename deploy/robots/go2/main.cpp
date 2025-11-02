#include "FSM/CtrlFSM.h"
#include "FSM/State_Passive.h"
#include "FSM/State_FixStand.h"
#include "FSM/State_RLBase.h"

std::unique_ptr<LowCmd_t> FSMState::lowcmd = nullptr;
std::shared_ptr<LowState_t> FSMState::lowstate = nullptr;
std::shared_ptr<Keyboard> FSMState::keyboard = std::make_shared<Keyboard>();

void init_fsm_state()
{
    auto lowcmd_sub = std::make_shared<unitree::robot::go2::subscription::LowCmd>();
    usleep(0.2 * 1e6);
    if(!lowcmd_sub->isTimeout())
    {
        spdlog::critical("The other process is using the lowcmd channel, please close it first.");
        unitree::robot::go2::shutdown();
        // exit(0);
    }
    FSMState::lowcmd = std::make_unique<LowCmd_t>();
    FSMState::lowstate = std::make_shared<LowState_t>();
    spdlog::info("Waiting for connection to robot...");
    FSMState::lowstate->wait_for_connection();
    spdlog::info("Connected to robot.");
}

int main(int argc, char** argv)
{
    // Load parameters
    auto vm = param::helper(argc, argv);

    std::cout << " --- Unitree Robotics --- \n";
    std::cout << "     Go2 Controller \n";

    // Unitree DDS Config
    unitree::robot::ChannelFactory::Instance()->Init(0, vm["network"].as<std::string>());

    init_fsm_state();

    // Initialize FSM
    auto & joy = FSMState::lowstate->joystick;
    auto fsm = std::make_unique<CtrlFSM>(new State_Passive(FSMMode::Passive));
    
    // Support both joystick and keyboard
    fsm->states.back()->registered_checks.emplace_back(
        std::make_pair(
            [&]()->bool{ 
                FSMState::keyboard->update();
                return (joy.LT.pressed && joy.A.on_pressed) || 
                       (FSMState::keyboard->key() == "f" || FSMState::keyboard->key() == "F"); 
            }, // L2 + A or keyboard 'F'
            (int)FSMMode::FixStand
        )
    );
    fsm->add(new State_FixStand(FSMMode::FixStand));
    fsm->states.back()->registered_checks.emplace_back(
        std::make_pair(
            [&]()->bool{ 
                FSMState::keyboard->update();
                return joy.start.on_pressed || 
                       (FSMState::keyboard->key() == "\n" || FSMState::keyboard->key() == "\r"); 
            }, // Start button or keyboard Enter
            FSMMode::Velocity
        )
    );
    fsm->add(new State_RLBase(FSMMode::Velocity, "Velocity"));

    std::cout << "Control Options:\n";
    std::cout << "  Gamepad: Press [L2 + A] to enter FixStand mode, then [Start] to control.\n";
    std::cout << "  Keyboard: Press [F] to enter FixStand mode, then [Enter] to control.\n";
    std::cout << "\nKeyboard Movement Controls (after entering Velocity mode):\n";
    std::cout << "  [W] - Forward     [S] - Backward\n";
    std::cout << "  [A] - Left        [D] - Right\n";
    std::cout << "  [Q] - Turn Left   [E] - Turn Right\n";

    while (true)
    {
        sleep(1);
    }
    
    return 0;
}

