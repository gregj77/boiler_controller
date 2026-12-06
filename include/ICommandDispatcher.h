#pragma once

#include "RuleSetup.h"

class IRule;

class ICommandDispatcher {
    public:
        virtual ~ICommandDispatcher() = default;

        virtual void dispatchCommand(const Command& cmd) = 0;

        virtual void registerTimer(IRule& sender, uint32_t intervalMillis, bool recurring) = 0;

        virtual void stopRule(IRule& rule, StopReason reason) = 0;
};
