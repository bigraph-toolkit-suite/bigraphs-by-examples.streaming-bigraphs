package org.example;

import edu.wpi.rail.jrosbridge.messages.Message;

/**
 * @author Dominik Grzelak
 */
@FunctionalInterface
public interface RosMessageHandler {
    void handle(Message message) throws Exception;
}