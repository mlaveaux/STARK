
package it.unicam.quasylab.jspear.examples.mcrl2;

import java.io.IOException;
import java.util.ArrayList;

import org.apache.commons.math3.random.RandomGenerator;

import it.unicam.quasylab.jspear.ControlledSystem;
import it.unicam.quasylab.jspear.DefaultRandomGenerator;
import it.unicam.quasylab.jspear.EvolutionSequence;
import it.unicam.quasylab.jspear.ds.DataState;
import it.unicam.quasylab.jspear.ds.DataStateUpdate;

public class Main {
    public static void main(String[] args) throws IOException, InterruptedException {

        // Parse command line arguments
        String toolPath = null;
        String lpsFile = null;

        for (String arg : args) {
            if (arg.startsWith("--toolpath=")) {
                toolPath = arg.substring("--toolpath=".length());
            } else {
                lpsFile = arg;
            }
        }

        // Check if required arguments are provided
        if (toolPath == null) {
            System.out.println("Error: --toolpath is required");
            System.exit(1);
        }

        if (lpsFile == null) {
            System.err.println("Error: LPS file path is required");
            System.err.println("Usage: java Main --toolpath=<path> <lps_file>");
            System.exit(1);
        }

        // Append lpssim to the toolPath
        if (!toolPath.endsWith("/") && !toolPath.endsWith("\\")) {
            toolPath += System.getProperty("file.separator");
        }
        toolPath += "lpssim";

        System.out.println("Using lpssim: " + toolPath);
        System.out.println("LPS file: " + lpsFile);


        RandomGenerator rand = new DefaultRandomGenerator();

        MCRL2Controller controller = new MCRL2Controller(toolPath, lpsFile);

        ControlledSystem system = new ControlledSystem(controller, (rg, ds) -> ds.apply(getEnvironmentUpdates(rg, ds)), controller.getInitialState());

        EvolutionSequence sequence = new EvolutionSequence(rand, rg -> system, 1);
        sequence.generateUpTo(100);

        controller.stop();
    }

    public static ArrayList<DataStateUpdate> getEnvironmentUpdates(RandomGenerator rg, DataState state) {
        return new ArrayList<>();
    }
}