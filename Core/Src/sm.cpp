#include "sm.h"

StateMachine::StateMachine(std::uint8_t initialState,
                           std::uint8_t stateCount,
                           void* context)
{
    Init(initialState, stateCount, context);
}

void StateMachine::Init(std::uint8_t initialState,
                        std::uint8_t stateCount,
                        void* context)
{
    if (stateCount > kMaxStates)
    {
        stateCount = kMaxStates;
    }

    this->stateCount = stateCount;
    this->context = context;
    ForceState(initialState);

    for (std::uint8_t i = 0; i < kMaxStates; ++i)
    {
        actions[i] = nullptr;
        transitions[i] = nullptr;
    }
}

void StateMachine::SetStateBehavior(std::uint8_t state,
                                    StateAction action,
                                    StateTransition transition)
{
    if (state < stateCount)
    {
        actions[state] = action;
        transitions[state] = transition;
    }
}

void StateMachine::SetContext(void* context)
{
    this->context = context;
}

void StateMachine::ForceState(std::uint8_t state)
{
    if (state < stateCount)
    {
        currentState = state;
    }
}

std::uint8_t StateMachine::GetState() const
{
    return currentState;
}

void StateMachine::Update()
{
    if (currentState >= stateCount)
    {
        return;
    }

    if (actions[currentState] != nullptr)
    {
        actions[currentState](context);
    }

    if (transitions[currentState] != nullptr)
    {
        std::uint8_t nextState = transitions[currentState](context);
        if (nextState < stateCount)
        {
            currentState = nextState;
        }
    }
}
