package org.firstinspires.ftc.teamcode.mechanism;

import java.io.File;
import java.io.FileWriter;
import java.io.BufferedWriter;
import java.io.IOException;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

public class RobotLogger {

    private BufferedWriter writer;
    private File logFile;

    public void start(String opModeName, String[] headers) {
        try {
            File directory = new File(AppUtil.ROBOT_DATA_DIR, "RobotLogs");

            if (!directory.exists()) {
                directory.mkdirs();
            }

            SimpleDateFormat dateFormat =
                    new SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US);

            String timestamp = dateFormat.format(new Date());

            String fileName = opModeName + "_" + timestamp + ".csv";

            logFile = new File(directory, fileName);

            writer = new BufferedWriter(new FileWriter(logFile));
            writer.write(String.join(",", headers));
            writer.newLine();
            writer.flush();
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    public void log(Object... values) {
        if (writer == null) return;

        try {
            StringBuilder row = new StringBuilder();

            for (int i = 0; i < values.length; i++) {
                if (i > 0) {
                    row.append(",");
                }

                row.append(values[i]);
            }

            writer.write(row.toString());
            writer.newLine();
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    public void flush() {
        try {

            if (writer != null) {
                writer.flush();
            }

        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    public void close() {
        try {

            if (writer != null) {
                writer.flush();
                writer.close();
                writer = null;
            }

        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    public File getLogFile() {
        return logFile;
    }

}
