package org.example;

import edu.wpi.rail.jrosbridge.Ros;
import edu.wpi.rail.jrosbridge.Topic;
import org.bigraphs.framework.converter.jlibbig.JLibBigBigraphDecoder;
import org.bigraphs.framework.core.datatypes.NamedType;
import org.bigraphs.framework.core.datatypes.StringTypedName;
import org.bigraphs.framework.core.exceptions.IncompatibleSignatureException;
import org.bigraphs.framework.core.exceptions.InvalidConnectionException;
import org.bigraphs.framework.core.exceptions.builder.TypeNotExistsException;
import org.bigraphs.framework.core.exceptions.operations.IncompatibleInterfaceException;
import org.bigraphs.framework.core.impl.BigraphEntity;
import org.bigraphs.framework.core.impl.pure.PureBigraph;
import org.bigraphs.framework.core.impl.pure.PureBigraphBuilder;
import org.bigraphs.framework.core.impl.signature.DynamicControl;
import org.bigraphs.framework.core.impl.signature.DynamicSignature;
import org.bigraphs.framework.core.reactivesystem.BigraphMatch;
import org.bigraphs.framework.core.reactivesystem.ConditionalParametricRuleDecorator;
import org.bigraphs.framework.core.reactivesystem.InstantiationMap;
import org.bigraphs.framework.core.reactivesystem.ParametricReactionRule;
import org.bigraphs.framework.core.utils.emf.EMFUtils;
import org.bigraphs.framework.simulation.matching.AbstractBigraphMatcher;
import org.bigraphs.framework.simulation.matching.MatchIterable;
import org.bigraphs.framework.simulation.matching.pure.PureBigraphParametricMatch;
import org.bigraphs.framework.simulation.matching.pure.PureReactiveSystem;
import org.bigraphs.model.bigraphBaseModel.impl.BigraphBaseModelPackageImpl;
import org.bigraphs.spring.data.cdo.CdoTemplate;
import org.eclipse.emf.cdo.common.id.CDOID;
import org.eclipse.emf.cdo.common.model.CDOPackageRegistry;
import org.eclipse.emf.cdo.util.CDOUtil;
import org.eclipse.emf.ecore.EObject;
import org.eclipse.emf.ecore.EPackage;
import org.springframework.beans.factory.annotation.Autowired;
import org.springframework.beans.factory.annotation.Value;
import org.springframework.boot.CommandLineRunner;
import org.springframework.boot.SpringApplication;
import org.springframework.boot.autoconfigure.SpringBootApplication;
import org.springframework.context.annotation.Import;

import javax.json.JsonObject;
import java.util.*;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.stream.Collectors;

import static org.bigraphs.framework.core.factory.BigraphFactory.*;
import static org.bigraphs.framework.core.factory.BigraphFactory.ops;
import static org.bigraphs.framework.core.factory.BigraphFactory.pureBuilder;
import static org.bigraphs.framework.core.factory.BigraphFactory.pureLinkings;
import static org.bigraphs.framework.core.factory.BigraphFactory.purePlacings;
import static org.bigraphs.framework.core.utils.BigraphUtil.toBigraph;


/**
 * Main entry point of the application.
 *
 * @author Dominik Grzelak
 */
@SpringBootApplication
@Import(value = {CDOServerConfig.class})
public class Application implements CommandLineRunner {

    @Autowired
    protected CdoTemplate template;

    public static void main(String[] args) {
        BigraphBaseModelPackageImpl.init();
        SpringApplication.run(Application.class, args);
    }

    @Value("${server.port:8080}")
    private String port;

    @Override
    public void run(String... args) throws Exception {
        // Wait a little bit for a graceful start ...
        Thread.sleep(2500);

        // /////////////////////////////////////////////////////////////////////////////////////////////////////////////
        // Initialization
        // /////////////////////////////////////////////////////////////////////////////////////////////////////////////

        prepareDatabase();

        AtomicBoolean canMatchAgain = new AtomicBoolean(false);

        final EPackage MM = createOrGetBigraphMetaModel(sig());
        PureBigraph dronePartInit = droneModel();
        PureBigraph varPartInit = varModel();
        PureBigraph compositeInit = merge(dronePartInit, varPartInit, true);

        // save in repo
        dronePartInit = toBigraph(MM, template.insert(dronePartInit.getInstanceModel(), "/drone"), sig());
        varPartInit = toBigraph(MM, template.insert(varPartInit.getInstanceModel(), "/var"), sig());
        compositeInit = toBigraph(MM, template.insert(compositeInit.getInstanceModel(), "/composed"), sig());

        // CDO Update Strategy: Overwrite always the same bigraph object in the Database.
        // Therefore, the ID is stored for later retrieval
        CDOID cdoIdDrone = CDOUtil.getCDOObject(dronePartInit.getInstanceModel()).cdoID();
        CDOID cdoIdVar = CDOUtil.getCDOObject(varPartInit.getInstanceModel()).cdoID();

        // Subscribe to ROS2 topics and fetch relevant message
        // The message handler update the bigraph node attribute with the latest data.
        fetchRosMessages("localhost", "/echo", "std_msgs/Int16", message -> {
            System.out.println("From ROS2: " + message.toString());
            JsonObject jsonObject = message.toJsonObject();
            int value = jsonObject.getInt("data");

            // Convert the EObject to a PureBigraph object for high-level access
            EObject containerOfType = EMFUtils.getRootContainer(
                    Objects.requireNonNull(template.find(cdoIdVar, EObject.class, "/var", false))
            );
            PureBigraph bigraph1 = toBigraph(MM, containerOfType, sig());

            // Access the streaming attributes and update the value with the new from ROS2 message
            BigraphEntity.NodeEntity<DynamicControl> Ni = bigraph1.getNodes()
                    .stream()
                    .filter(x -> x.getControl().getNamedType().stringValue().equals("Ni"))
                    .findFirst()
                    .orElseThrow(() -> new RuntimeException("Node 'Ni' not found"));

            Map<String, Object> attributes = Ni.getAttributes();
            attributes.put("key", value);
            System.out.println("New value is = " + attributes.get("key"));

            Ni.setAttributes(attributes);
            template.save(bigraph1.getInstanceModel(), "/var");
            canMatchAgain.set(true);
        });

        // Create the Rule (Parametrized)
//        ParametricReactionRule<PureBigraph> high = modifyEnergyLevelRule("HIGH");
//        ParametricReactionRule<PureBigraph> medium = modifyEnergyLevelRule("MEDIUM");
        ParametricReactionRule<PureBigraph> low = modifyEnergyLevelRule("LOW");
        // Decorate the Rule:
        ConditionalParametricRuleDecorator<PureBigraph> conditionalRule = new ConditionalParametricRuleDecorator<>(
                low,
                (theAgent, theRule, match) -> {
                    BigraphEntity.NodeEntity<DynamicControl> Ni = theAgent.getNodes()
                            .stream().filter(x -> x.getControl().getNamedType().stringValue().equals("Ni")).findFirst().get();
                    Map<String, Object> attributes = Ni.getAttributes();
                    if (attributes.get("key") != null) {
                        Integer value = (Integer) attributes.get("key");
                        if (value <= 500) {
                            return true;
                        }
                    }
                    return false;
                }
        );




        // /////////////////////////////////////////////////////////////////////////////////////////////////////////////
        // Main Loop
        // /////////////////////////////////////////////////////////////////////////////////////////////////////////////

        System.out.println("Application has successfully started ...");

        while (true) {
            Thread.sleep(100);

            // Retrieve the latest model from the CDO Database and Build the composite model
            PureBigraph bVarPart = toBigraph(MM, template.find(cdoIdVar, EObject.class, "/var"), sig());
            PureBigraph bDronePart = toBigraph(MM, template.find(cdoIdDrone, EObject.class, "/drone"), sig());
            PureBigraph fullModel = merge(bDronePart, bVarPart, true);

            // Low level access to the matching and rewrite functionality
            // Conditional rule based on attribute evaluation (rule shall actually match query the varspace of the drone model)
            AbstractBigraphMatcher<PureBigraph> matcher = AbstractBigraphMatcher.create(PureBigraph.class);
            Iterator<BigraphMatch<PureBigraph>> iterator = matcher.match(fullModel, low).iterator();
            if (iterator.hasNext()) {
                BigraphMatch<PureBigraph> match = iterator.next();
                // We have a match - attributes are now evaluated
                if (conditionalRule.isMatchValid(bVarPart, conditionalRule, match) && canMatchAgain.get()) {
                    System.out.println("Value is low!");
                    canMatchAgain.set(false);
                    // use other rule instead of high -> medium (we can do this technically)
                    PureBigraph result = new PureReactiveSystem().buildParametricReaction(fullModel, match, low);
                    template.insert(result.getInstanceModel(), "/composed");

                    // We do not need to update the varPart because only attributes are changed. So the structure remains the same and ID doesn't change.

                    // Keep also the parts up-to-date as well
                    PureBigraph dronePartDecomposed = decompose(result, matcher);
                    EObject inserted = template.insert(dronePartDecomposed.getInstanceModel(), "/drone");
                    cdoIdDrone = CDOUtil.getCDOObject(inserted).cdoID();
                }
            }
        }
    }

    private void prepareDatabase() throws Exception {
        DynamicSignature sig = sig();
        EPackage MM = createOrGetBigraphMetaModel(sig);

        EPackage.Registry.INSTANCE.put(MM.getNsURI(), MM);
        CDOPackageRegistry.INSTANCE.put(MM.getNsURI(), MM);
        template.getCDOPackageRegistry().put(MM.getNsURI(), MM);

        // "Low-level" registration
//        for (EClassifier each : bigraphMetaModel.getEClassifiers()) {
//            if (sig.getControlByName(each.getName()) != null) {
//                template.getCDOPackageRegistry().put(bigraphMetaModel.getNsURI() + "#" + each.getName(), each);
//            }
//        }

        template.removeAll("/drone");
        template.removeAll("/var");
        template.removeAll("/composed");
    }

    // Bigraph Specification ///////////////////////////////////////////////////////////////////////////////////////////

    private DynamicSignature sig() {
        return pureSignatureBuilder()
                .add("Drone", 0)
                .add("VarSpace", 0)
                .add("HIGH", 0)
                .add("MEDIUM", 0)
                .add("LOW", 0)
                .add("EnergyD", 0)
                .add("EnergyC", 0)
                .add("Ref", 1)
                .add("Var", 1)
                .add("Ni", 0)
                .create();
    }

    private PureBigraph varModel() throws InvalidConnectionException, TypeNotExistsException {
        return pureBuilder(sig())
                .root().child("VarSpace").down()
                .child("Var").linkOuter("eref").down().child("Ni")
                .create();
    }

    private PureBigraph droneModel() throws InvalidConnectionException, TypeNotExistsException {
        return pureBuilder(sig())
                .root().child("Drone").down()
                .child("EnergyC").down().child("Ref").linkOuter("eref").up()
                .child("EnergyD").down().child("HIGH")
                .create();
    }

    private PureBigraph merge(PureBigraph uavModel, PureBigraph varspace, boolean closeOuterRefLink) throws IncompatibleSignatureException, IncompatibleInterfaceException {
        if (closeOuterRefLink) {
            Set<NamedType<?>> union = new HashSet<>(union(uavModel.getOuterNames().stream().map(BigraphEntity.Link::getName).collect(Collectors.toList()),
                    varspace.getOuterNames().stream().map(BigraphEntity.Link::getName).collect(Collectors.toList())).stream().map(StringTypedName::of).collect(Collectors.toSet()));
            return ops(
                    pureLinkings(uavModel.getSignature()).closure(union))
                    .compose(ops(uavModel).merge(varspace))
                    .getOuterBigraph();
        } else {
            return ops(uavModel).merge(varspace).getOuterBigraph();
        }
    }

    private ParametricReactionRule<PureBigraph> getDroneContextRule() throws Exception {
        PureBigraphBuilder<DynamicSignature> redexB = pureBuilder(sig());
        PureBigraphBuilder<DynamicSignature> reactumB = pureBuilder(sig());

        redexB.root()
                .child("VarSpace").down().child("Var").linkOuter("eref").down().site();
        reactumB.root()
                .child("VarSpace").down().child("Var").linkOuter("eref").down().site();
        return new ParametricReactionRule<>(redexB.create(), reactumB.create());
    }

    private ParametricReactionRule<PureBigraph> modifyEnergyLevelRule(String energyLevel) throws Exception {
        PureBigraphBuilder<DynamicSignature> redexB = pureBuilder(sig());
        PureBigraphBuilder<DynamicSignature> reactumB = pureBuilder(sig());

        redexB.root()
                .child("Drone").down()
                .site()
                .child("EnergyC").down().child("Ref").linkInner("tmp").up()
                .child("EnergyD").down().site()
                .top()
                .child("VarSpace").down().child("Var").linkInner("tmp").down().site();
        redexB.closeInner("tmp", false);

        reactumB.root()
                .child("Drone").down()
                .site()
                .child("EnergyC").down().child("Ref").linkInner("tmp").up()
                .child("EnergyD").down().child(energyLevel) //.site()
                .top()
                .child("VarSpace").down().child("Var").linkInner("tmp").down().site();
        reactumB.closeInner("tmp", false);
        InstantiationMap instantiationMap = InstantiationMap.create(2);
        instantiationMap.map(0, 0);
        instantiationMap.map(1, 2);
        return new ParametricReactionRule<>(redexB.create(), reactumB.create(), instantiationMap);
    }

    public PureBigraph decompose(PureBigraph result, AbstractBigraphMatcher<PureBigraph> matcher) throws Exception {
        // What follows is some algebra to factor the bigraph into the original form (as stored in CDO)
        // That is, when storing the bigraph as in the original form, we make bigraph ground again and convert inner names to outer names

        ParametricReactionRule<PureBigraph> matchUAVContextRule = getDroneContextRule();
        MatchIterable<BigraphMatch<PureBigraph>> matchCtx = matcher.match(result, matchUAVContextRule);
        Iterator<BigraphMatch<PureBigraph>> iteratorCtxMatch = matchCtx.iterator();
        PureBigraphParametricMatch match1 = (PureBigraphParametricMatch) iteratorCtxMatch.next();
        PureBigraph context = new JLibBigBigraphDecoder().decode(match1.getJLibMatchResult().getContext(), sig());

        PureBigraph elem = ops(purePlacings(sig()).barren())
                .juxtapose(pureLinkings(sig()).identity("eref")).getOuterBigraph();
        PureBigraph factoredTmp = ops(context).compose(elem).getOuterBigraph();
        PureBigraphBuilder<DynamicSignature> b = pureBuilder(sig());
        b.createOuter("eref");
        factoredTmp = ops(factoredTmp).parallelProduct(b.create()).getOuterBigraph();
        return ops(factoredTmp).parallelProduct(pureLinkings(sig()).identity("eref"))
                .compose(b.create())
                .getOuterBigraph();
    }

    // /////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Helper //

    private static <T> List<T> union(List<T> list1, List<T> list2) {
        Set<T> set = new HashSet<T>();

        set.addAll(list1);
        set.addAll(list2);

        return new ArrayList<T>(set);
    }

    public void fetchRosMessages(String host, String topic, String type, RosMessageHandler handler) {
        Ros ros = new Ros(host);
        ros.connect();

        Topic echo = new Topic(ros, topic, type);

        echo.subscribe(message -> {
            try {
                handler.handle(message);
            } catch (Exception e) {
                e.printStackTrace();
            }
        });
    }

    // /////////////////////////////////////////////////////////////////////////////////////////////////////////////////
}
