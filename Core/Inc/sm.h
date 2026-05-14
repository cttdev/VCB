#ifndef SM_H
#define SM_H

#include <cstdint>

class StateMachine
{
public:
    using StateAction = void (*)(void* context);
    using StateTransition = std::uint8_t (*)(void* context);

    static constexpr std::uint8_t kMaxStates = 8;

    StateMachine(std::uint8_t initialState = 0,
                 std::uint8_t stateCount = kMaxStates,
                 void* context = nullptr);

    void Init(std::uint8_t initialState,
              std::uint8_t stateCount,
              void* context = nullptr);
    void SetStateBehavior(std::uint8_t state,
                          StateAction action,
                          StateTransition transition);
    void SetContext(void* context);
    void ForceState(std::uint8_t state);
    std::uint8_t GetState() const;
    void Update();

private:
    std::uint8_t currentState;
    std::uint8_t stateCount;
    void* context;
    StateAction actions[kMaxStates];
    StateTransition transitions[kMaxStates];
};

#endif /* SM_H */
