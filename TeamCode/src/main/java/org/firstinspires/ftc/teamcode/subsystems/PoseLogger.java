
package org.firstinspires.ftc.teamcode.subsystems;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;

import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.TimeUnit;

public class PoseLogger {

    private static final int PORT = 5005;

    private final String laptopIP;

    private final BlockingQueue<String> queue =
            new ArrayBlockingQueue<>(4096);

    private Thread senderThread;
    private volatile boolean running = false;

    private long startTime;

    public PoseLogger(String laptopIP) {
        this.laptopIP = laptopIP;
    }

    public void start() {

        startTime = System.nanoTime();
        running = true;

        senderThread = new Thread(() -> {

            try (DatagramSocket socket = new DatagramSocket()) {

                InetAddress address =
                        InetAddress.getByName(laptopIP);

                while (running || !queue.isEmpty()) {

                    String message = queue.poll(
                            100,
                            TimeUnit.MILLISECONDS
                    );

                    if (message == null) {
                        continue;
                    }

                    byte[] data = message.getBytes("UTF-8");

                    DatagramPacket packet =
                            new DatagramPacket(
                                    data,
                                    data.length,
                                    address,
                                    PORT
                            );

                    socket.send(packet);
                }

            } catch (Exception e) {
                e.printStackTrace();
            }

        });

        senderThread.setName("PoseLogger-Sender");
        senderThread.start();
    }

    public void logPose(
            double x,
            double y,
            double heading) {

        if (!running) return;

        long timestamp =
                (System.nanoTime() - startTime) / 1_000_000;

        String message =
                timestamp + "," +
                        x + "," +
                        y + "," +
                        heading;

        // Never block the OpMode loop.
        queue.offer(message);
    }

    public void stop() {

        running = false;

        try {
            if (senderThread != null) {
                senderThread.join(2000);
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}
